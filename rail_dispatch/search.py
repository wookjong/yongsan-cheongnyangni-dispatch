"""사건이 생길 때마다 다시 계획하는 Beam Search: 출발 열차 -> 앞 열차부터 속도 순으로 확장한다."""
import json
import math
import multiprocessing
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field
from .config import effective_weight
from .physics import Unsafe, front_order

POOL = None  # 병렬 평가용 프로세스 묶음(처음 쓸 때 만들고 계속 다시 쓴다)


def predict_task(args):
  # 다른 프로세스에서 후보 하나를 예측한다. 결과는 직렬 평가와 같다.
  config, world, plan, scope, horizon = args
  return Scheduler(config).predict(world, plan, scope, horizon)


@dataclass
class Plan:
  # Beam의 원소 하나에 해당하는 배차 계획이다.
  # order: 열차 ID의 진입 순서이다. 이미 진입한 열차의 순서는 바꾸지 않는다.
  # gates: 열차별 '진입 허용시각'이다. 실제 진입은 물리·안전 제약으로 더 늦어질 수 있다.
  # modes: 열차별 속도 정책 이름이다. 실제 목표속도 계산은 physics.py에서 수행한다.
  # score: 전체 대상 열차의 예측 비용이며 작을수록 우수하다.
  order: list
  gates: dict
  modes: dict
  score: float = math.inf
  loops: dict = field(default_factory=dict)
  loop_waits: dict = field(default_factory=dict)
  ws_waits: dict = field(default_factory=dict)

  def copy(self):
    # 자식 후보의 변경이 부모 후보나 같은 Beam의 다른 후보에 영향을 주지 않도록 복사한다.
    return Plan(list(self.order), dict(self.gates), dict(self.modes), self.score,
                dict(self.loops), dict(self.loop_waits), dict(self.ws_waits))

  def key(self):
    # 동일 계획을 식별하는 불변 튜플이다. 비용은 계획의 결과이므로 키에서 제외한다.
    # gates와 modes는 딕셔너리 삽입 순서가 달라도 같은 내용이면 같은 키가 되도록 정렬한다.
    return (tuple(self.order), tuple(sorted(self.gates.items())), tuple(sorted(self.modes.items())),
            tuple(sorted(self.loops.items())), tuple(sorted(self.loop_waits.items())),
            tuple(sorted(self.ws_waits.items())))


def plan_order(plan):
  # 비용으로 정렬한다. 비용이 같으면 기본 속도 정책(timetable)에서 벗어난 열차가 적은 후보를 앞에 둔다.
  # 이득 없는 벗어남을 고르지 않기 위해서다. 그래도 같으면 Python의 안정 정렬로 기존 후보 순서를 유지한다.
  # 열차 우선순위는 cost()의 가중치에 이미 포함되므로 여기서 다시 더하지 않는다.
  return round(plan.score, 6), sum(mode != "timetable" for mode in plan.modes.values())


class Scheduler:
  def __init__(self, config, policy="beam", progress=None):
    # progress는 터미널에 탐색 진행 상태를 알리는 콜백이다.
    # last_update는 시뮬레이션 시각이고, last_eval_wall은 실제 컴퓨터의 경과시간이다.
    self.config = config
    self.policy = policy
    self.progress = progress
    self.last_update = -math.inf
    self.last_horizon = set()
    self.last_prediction = {}
    self.last_eval_wall = 0
    self.search_count = 0
    self.evaluations = 0
    self.rejected = 0
    self.history = []
    # 최소 재탐색 간격 때문에 즉시 처리하지 못한 이벤트도 다음 탐색까지 보존한다.
    self.pending_reasons = set()
    # 지연을 이미 감지한 열차다. 같은 열차의 지연으로 재탐색을 반복하지 않는다.
    self.delayed = set()
    # Beam이 기본 정책(FCFS와 같은 시간표 순서·준비 즉시 출발·시간표 추종 속도)에서 벗어난 판단 기록이다.
    self.deviations = []
    self.last_deviation_keys = set()

  def lookahead(self, world):
    # 예측 시간(초)이다. 기본은 lookahead_s이고, 곧 출발할 화물이 있으면 화물 출발 후보 범위만큼 늘린다.
    # 화물을 몇 분 늦추는 후보는 그 뒤에 막히는 열차까지 봐야 공정하게 비교된다(짧은 창이면 화물을 계속 미룬다).
    c = self.config
    end = world.t + c.lookahead_s
    freight = any(t.service.kind == "FREIGHT" and t.entered is None and t.service.departure <= end
                  for t in world.trains.values())
    return c.lookahead_s + (c.freight_departure_window_s if freight else 0)

  def scope(self, world):
    # 예측 대상은 이미 등장한 미완료 열차와 Look-ahead 안에 예정 출발하는 열차다.
    # 지연되어 출발 준비가 늦어진 열차도 원래 예정시각이 창 안이면 평가에서 제외하지 않는다.
    # 이 집합은 비용 평가 대상이며, 개별 후보에서는 복제한 전체 World를 시뮬레이션한다.
    end = world.t + self.lookahead(world)
    return {t.id for t in world.trains.values() if t.state != "DONE" and
            (t.state != "PENDING" or t.service.departure <= end)}

  def reasons(self, world):
    # FCFS는 규칙 기반 기본 정책이다. 재탐색 없이 시간표 순서를 지키고, 준비되면 바로 출발하며,
    # 모든 열차가 시간표 추종 속도(timetable)로 달린다. 지연이 생기면 그 속도 정책이 최고속도까지 올린다.
    if self.policy != "beam":
      self.rule_overtake(world)
      return []
    # 모두 도착한 뒤 출구 자원만 반환 중이라면 배차를 바꿀 대상이 없어 탐색하지 않는다.
    if all(t.arrived is not None for t in world.trains.values()):
      self.pending_reasons.clear()
      return []
    scope = self.scope(world)
    reasons = set()
    # 창이 앞으로 이동하면서 새로운 열차가 들어오면 이전 계획을 재검토한다.
    if scope - self.last_horizon:
      reasons.add("LOOKAHEAD_NEW_TRAIN")
    pending = world.unfinished()
    event_kinds = {event["event"] for event in world.events}
    # 다른 열차의 자원 제약 때문에 실제 다음 단계 이동량이 감소할 때만 추종/진입 제약을 알린다.
    # 정상 가속·역 정차 제동·자기 계획시각 대기는 제약 없는 이동과 비교하여 제외한다.
    # 제약 해제는 3초 연속 확인하므로 일시적 경계 변화로 이벤트가 반복되는 현상을 줄인다.
    for kind in ("APPROACH", "INCIDENT", "INCIDENT_END", "CATCH_UP", "ENTRY_BLOCKED", "CONSTRAINT_CLEARED", "ARRIVAL"):
      if kind in event_kinds:
        reasons.add(kind)
    if pending and "BLOCK_RELEASE" in event_kinds:
      # 후미가 빠지면 폐색과 뒤에 남은 예약을 즉시 반환한다. 추가 시간 지연은 없다.
      first = world.trains[pending[0]]
      if first.state == "APPROACH" and first.blocked:
        reasons.add("ENTRY_RESOURCE_CHANGED")
    if any(world.trains[i].state == "APPROACH" and
           world.gates[i] <= world.t and world.gates[i] > self.last_update for i in pending):
      reasons.add("PLAN_DUE")
    # 직전 탐색에서 저장한 짧은 예측 시점과 실제 시점이 일치할 때 위치 차이를 확인한다.
    for ident, (expected_time, expected_x) in self.last_prediction.items():
      if abs(world.t - expected_time) < self.config.dt_s / 2:
        if abs(world.trains[ident].x - expected_x) > self.config.block_length_m / 2:
          reasons.add("PREDICTION_DEVIATION")
    # 기본 정책의 회복 상한 속도로도 예정 도착보다 delay_trigger_s 넘게 늦을 열차가 새로 생기면 재계획한다.
    # 청량리 정차 제동에 들어간 열차(남은 거리 <= 제동거리 + 폐색 1개)는 바꿀 판단이 없고 추정도 부정확해 제외한다.
    for ident in scope - self.delayed:
      train = world.trains[ident]
      stopping = train.v * train.v / (2 * train.service.vehicle.braking_mps2) + self.config.block_length_m
      if train.arrived is not None or (train.entered is not None and world.remaining_m(train) <= stopping):
        continue
      if self.predicted_delay(world, train) > self.config.delay_trigger_s:
        self.delayed.add(ident)
        reasons.add("DELAY_DETECTED")
    if world.t - self.last_update >= self.config.max_update_s:
      reasons.add("MAX_UPDATE_INTERVAL")
    self.pending_reasons.update(reasons)
    # 새 운행 중 장애는 즉시 처리하고, 나머지 이벤트는 최소 간격으로 묶어 처리한다.
    # 여기서 탐색하지 않는 단계에도 물리 엔진의 안전 검사는 계속 실행된다.
    urgent = "INCIDENT" in reasons
    if urgent or world.t - self.last_update >= self.config.min_update_s:
      return sorted(self.pending_reasons)
    return []

  def predicted_delay(self, world, train):
    # 기본 정책의 회복 상한 속도로 달려도 남는 예정 도착 지연이다(음수면 시간표를 지킬 수 있다).
    if train.arrived is not None:
      return train.arrived - train.service.arrival
    cap = world.recovery_limit(train)
    if train.state == "PENDING":
      # 아직 출현 전이면 출현 위치(출발역 또는 접근 선로 시작)에서 정지 출발한다고 본다.
      start = max(world.t, train.spawn_at)
      return start + world.minimum_time(train, cap) - train.service.arrival
    return world.t + world.minimum_time(train, cap) - train.service.arrival

  def apply(self, world, plan):
    # 실제 World에 적용하면 운행 계획이 바뀌고, 복제 World에 적용하면 후보 평가가 된다.
    # 위치·속도를 직접 바꾸지 않고 이후 물리 단계에서 사용할 계획만 전달한다.
    world.order = list(plan.order)
    world.gates = dict(plan.gates)
    world.modes = dict(plan.modes)
    for ident, wait in plan.ws_waits.items():
      if world.trains[ident].service.ws_wait_s != wait:
        world.set_ws_route(ident, wait)
    for ident, enabled in plan.loops.items():
      wait_s = plan.loop_waits.get(ident, 0.0)
      if (world.trains[ident].service.loop != enabled or
          world.trains[ident].service.loop_wait_s != wait_s):
        world.set_overtake_route(ident, enabled, wait_s)

  def cost(self, world, scope):
    # 300초 예측이 끝난 상태에서 대상 열차 전체의 비용을 계산한다.
    # 실제 또는 예측된 진입·도착시각을 원래 시간표와 비교한다.
    c = self.config
    total = 0.0
    for ident in scope:
      train = world.trains[ident]
      entry = train.entered
      if entry is None:
        # 아직 진입하지 않은 열차를 비용 0으로 두면 지연을 창 밖으로 미루게 된다.
        # 현재시각·준비시각·허용시각 및 남은 접근거리로 진입시각을 근사한다.
        gate = max(train.ready, world.gates[ident], world.t)
        approach = max(0, -train.x) / max(c.base_speed_kmh / 3.6, 1) if train.state != "PENDING" else 0
        entry = max(gate, world.t + approach)
      arrival = train.arrived
      if arrival is None:
        # 미진입 열차는 진입 추정시각부터, 진입한 열차는 현재 위치·속도에서 청량리 도착을 예측한다.
        # 창 밖의 추가 자원 경합까지 정확히 계산한 값은 아닌 말단 비용 근사다.
        arrival = self.predicted_time(world, train, entry)
        if world.modes.get(ident, "timetable") == "timetable":
          # 시간표 추종 열차는 회복 상한 속도로도 늦지 않는 한 예정 시각에 도착한다.
          arrival = max(train.service.arrival, arrival)
      # w_i * (출발편차 가중치 * |출발편차| + 도착편차 가중치 * |도착편차|)이다.
      # w_i 기본값은 KTX 3, ITX 2, 경의중앙·수인분당 1, 화물 0.5다.
      weight = effective_weight(train.service.weight, arrival - train.service.arrival,
                                c.quadratic_weight_scale_s)
      total += weight * (c.entry_weight * abs(entry - train.service.departure)
                         + c.arrival_weight * abs(arrival - train.service.arrival)
                         + c.station_weight * self.station_cost(world, train, entry))
      if train.arrived is None:
        # 미도착 열차의 누적 0속도 시간에 작은 보조 비용을 더한다.
        # 따라서 탐색 중 score에는 최종 보고서의 순수 절대편차 J 외에 이 항이 포함될 수 있다.
        total += c.unfinished_wait_weight * weight * train.wait_s
    return total

  def predicted_time(self, world, train, entry, x=None):
    # 위치 x(없으면 청량리 도착)를 떠나거나 지나는 예측 시각이다. 속도 정책별 속도로 가장 빨리 달린다고 본다.
    # 시간표 추종이면 회복 상한 속도, 아니면 그 정책의 목표속도다(막혀서 0이어도 시간표 추종 최저속도를 하한으로 둔다).
    # 미진입 열차는 진입 추정시각 entry에 진입점에서 출발하고, 아직 진입 전이라 목표속도 대신 기준 속도를 쓴다.
    c = self.config
    timetable = world.modes.get(train.id, "timetable") == "timetable"
    if train.entered is None:
      speed = world.recovery_limit(train) if timetable else c.base_speed_kmh
      return entry + train.stop_remaining + world.minimum_time(train, speed, x, entry=True)
    speed = world.recovery_limit(train) if timetable else max(world.target_speed(train), c.schedule_min_speed_kmh)
    return world.t + world.minimum_time(train, speed, x)

  def station_cost(self, world, train, entry):
    # 시간표 역(times)마다 |출발·통과시각 - 예정시각|의 합이다. 지난 역은 기록한 시각, 남은 역은 예측 시각을 쓴다.
    # 정차역은 예정 출발 전에 떠나지 않고, 시간표 추종 열차는 통과역도 일찍 지나지 않는다고 본다.
    timetable = world.modes.get(train.id, "timetable") == "timetable"
    total = 0.0
    for k, (x, at, stop) in enumerate(world.paths[train.id].timed):
      if k < len(train.passed):
        actual = train.passed[k]
      else:
        actual = self.predicted_time(world, train, entry, x)
        if timetable or stop:
          actual = max(at, actual)
      total += abs(actual - at)
    return total

  def predict(self, world, plan, scope, horizon_s=None):
    # 계획 하나를 복제 World에서 lookahead만큼 예측해 (비용, 안전 위반 메시지)를 돌려준다.
    future = world.clone()
    # 실제 운행 상태를 건드리지 않는 복제본이다. 아직 발생하지 않은 운행 중 장애는
    # clone()의 prediction 플래그에 의해 예측에 노출되지 않는다.
    self.apply(future, plan)
    end = world.t + (self.lookahead(world) if horizon_s is None else horizon_s)
    try:
      # 정한 예측시간이 지나거나 평가 대상이 모두 출구까지 통과하면 중단한다.
      # prepare/advance 내부에서 자원 예약·가감속·폐색 점유·안전 검사를 수행한다.
      while future.t < end and not all(future.trains[i].state == "DONE" for i in scope):
        future.prepare()
        future.advance()
      return self.cost(future, scope), None
    except Unsafe as exc:
      # 제동 불가능 등의 안전 위반이 예측되면 남은 시간을 끝까지 계산하지 않는다.
      return math.inf, str(exc)

  def evaluate(self, world, plan, scope, result=None):
    # 한 번의 재탐색 안에서 같은 계획을 다시 평가하지 않도록 결과를 재사용한다.
    # 실제 상태가 바뀐 다음 재탐색에서는 search()가 캐시를 비운다.
    # result는 prune()이 병렬로 미리 구한 predict() 결과다.
    key = plan.key()
    if key in self.cache:
      plan.score = self.cache[key]
      return plan
    plan.score, error = result or self.predict(world, plan, scope)
    if error is not None:
      # 무한대 비용을 부여하면 prune()에서 해당 후보가 제거된다.
      self.rejected += 1
      if len(self.rejection_examples) < 5:
        self.rejection_examples.append(error)
    self.evaluations += 1
    self.cache[key] = plan.score
    now = time.perf_counter()
    # 후보마다 출력하면 느려지므로 실제 시간 기준 약 1초 간격으로 진행 상태를 알린다.
    if self.progress and now - self.last_eval_wall > 1.0:
      self.progress({"stage": self.stage, "evaluations": self.evaluations,
                     "rejected": self.rejected, "time_s": world.t})
      self.last_eval_wall = now
    return plan

  def prune(self, candidates, world, scope, label):
    # 중복 제거 -> 전체 상태 예측 -> 안전한 후보만 비용순 정렬 -> 상위 B개 유지 순이다.
    unique = {}
    for plan in candidates:
      unique.setdefault(plan.key(), plan)
    # workers가 2 이상이면 아직 평가하지 않은 후보를 여러 프로세스에서 미리 예측한다.
    # 기록·캐시는 아래에서 후보 순서대로 남기므로 결과와 로그는 직렬 평가와 같다.
    results = {}
    todo = [plan for key, plan in unique.items() if key not in self.cache]
    if self.config.workers > 1 and len(todo) > 1:
      global POOL
      POOL = POOL or ProcessPoolExecutor(self.config.workers, mp_context=multiprocessing.get_context("spawn"))
      # scope는 목록으로 넘긴다. 다른 프로세스에서는 집합 순서가 달라져 cost()의 합이 끝자리에서 달라질 수 있다.
      tasks = [(self.config, world, plan, list(scope), self.lookahead(world)) for plan in todo]
      results = dict(zip((plan.key() for plan in todo), POOL.map(predict_task, tasks)))
    for key, plan in unique.items():
      self.evaluate(world, plan, scope, results.get(key))
    good = sorted((p for p in unique.values() if math.isfinite(p.score)), key=plan_order)
    beam = good[:self.config.beam_width]
    self.layers.append({"stage": label, "candidates": len(unique), "feasible": len(good),
                        "kept": len(beam), "best_cost": beam[0].score if beam else None})
    return beam

  def eligible(self, world, plan, depth, future_ids):
    # 이번 출발 결정 단계에 배치할 수 있는 열차 ID를 구한다.
    # depth 이전의 열차는 이 부분 계획에서 이미 순서가 선택된 상태다.
    remaining = [i for i in plan.order if i in future_ids]
    if depth >= len(remaining):
      return []
    first = remaining[depth]
    # 합류를 이미 확정한 열차(token)를 뒤로 보내 접근 중 급정지를 강요하지 않는다.
    committed = [i for i in remaining[depth:] if i in world.committed()]
    if committed:
      return committed[:1]
    if not self.config.allow_reorder:
      return [first]
    prefix = set(remaining[:depth])
    result, lanes = [], set()
    anchor = world.trains[first].service.departure
    # 맨 앞이 화물이면 화물 출발 후보 범위 안의 다른 선로 열차를 먼저 보낼 수 있다.
    freight = world.trains[first].service.kind == "FREIGHT"
    window = self.config.freight_departure_window_s if freight else self.config.reorder_window_s
    for ident in remaining[depth:]:
      train = world.trains[ident]
      lane = train.service.lane
      if lane in lanes:
        continue
      # 서로 다른 접근 선로의 맨 앞 열차만 비교한다. 같은 선로의 후행 열차는 건너뛴다.
      lanes.add(lane)
      if abs(train.service.departure - anchor) > window:
        continue
      # 같은 선로의 원래 선행 열차가 모두 앞 단계에서 선택되어 있어야 한다.
      # 따라서 main 선로 내부나 suin 선로 내부의 순서는 바꿀 수 없다.
      predecessors = [t.id for t in world.trains.values() if t.service.lane == lane and
                      (t.service.departure, t.id) < (train.service.departure, train.id) and t.entered is None]
      if all(p in prefix for p in predecessors):
        result.append(ident)
    return result or [first]

  def overtaking_candidates(self, world, plan, scope):
    # Beam: 추월할 수 있는 경우마다 앞 열차를 대피선(서빙고·왕십리)에 세우는 계획을 하나씩 만든다.
    candidates = []
    for _, ident, wait_s, code in self.overtakes(world, plan, scope):
      candidate = plan.copy()
      if code == "WS":
        candidate.ws_waits[ident] = wait_s
      else:
        candidate.loops[ident] = True
        candidate.loop_waits[ident] = wait_s
      candidates.append(candidate)
    return candidates

  def rule_overtake(self, world):
    # FCFS의 고정 규칙 추월이다(실제 관제의 운전정리 규칙에 해당한다).
    # 우선순위(가중치)가 더 높은 열차가 앞 열차 때문에 막혔고, 앞 열차가 아직 대피선 분기 전이면
    # 앞 열차를 대피선에 세워 먼저 보낸다. 예측·탐색 없이 지금 상태만 보고 정한다.
    plan = Plan(list(world.order), dict(world.gates), dict(world.modes),
                loops={i: t.service.loop for i, t in world.trains.items()},
                ws_waits={i: t.service.ws_wait_s for i, t in world.trains.items() if t.service.ws_wait_s is not None})
    done = set()
    for follower, ident, wait_s, code in self.overtakes(world, plan, set(world.trains)):
      leader = world.trains[ident]
      if follower.service.weight <= leader.service.weight or ident in done:
        continue
      done.add(ident)
      if code == "SB":
        # 시간표의 대피처럼 뒤 열차가 서빙고를 지날 때까지 대피선에서 기다린다.
        world.set_overtake_route(ident, True, 0.0, (follower.id,))
        value = {"station": "SB", "enabled": True, "yield_to": follower.id}
      else:
        world.set_ws_route(ident, 0.0, (follower.id,))
        value = {"station": "WS", "enabled": True, "yield_to": follower.id}
      self.deviations.append({"kind": "overtake", "train_id": ident, "time_s": world.t, "reasons": ["RULE"],
                              "value": value})

  def overtakes(self, world, plan, scope):
    # 추월할 수 있는 (뒤 열차, 앞 열차 id, 대피선 추가 대기, 역 코드) 목록이다.
    # 뒤 열차가 실제로 막혀 있을 때만 보고, 앞 열차가 대피선 진입 분기기를 지난 뒤에는 경로를 바꾸지 않는다.
    if not self.config.allow_overtake:
      return []
    result = []
    for follower in world.active():
      ident = follower.blocking_train
      if not follower.blocked or ident not in scope or ident not in world.trains:
        continue
      leader = world.trains[ident]
      path = world.paths[ident]
      follower_path = world.paths[follower.id]
      if leader.state in ("PENDING", "DONE") or follower_path.merge != path.merge:
        continue
      for code, loop in world.track["loops"].items():
        if code == "WS" and (not self.config.allow_ws_overtake or ident in plan.ws_waits):
          continue
        if code == "SB" and plan.loops.get(ident, leader.service.loop):
          continue
        if (code not in leader.service.stops or loop["main"] not in path.ids or
            loop["main"] not in follower_path.ids):
          continue
        entry_index = path.route.index(path.route.starts[path.route.ids.index(loop["entry"])])
        switch_x = path.route.starts[entry_index] - path.offset
        if leader.x >= switch_x - 1e-6:
          continue
        station_x = path.route.stops[code] - path.offset
        follower_station_x = follower_path.route.stops[code] - follower_path.offset
        clear_x = follower_station_x + leader.service.vehicle.length_m + follower.service.vehicle.length_m
        if follower.x >= clear_x:
          continue
        leader_eta = world.minimum_time(leader, world.recovery_limit(leader), station_x)
        follower_cap = min(self.config.line_speed_kmh, follower.service.vehicle.max_speed_kmh)
        follower_eta = world.minimum_time(follower, follower_cap, clear_x)
        wait_s = min(self.config.overtake_wait_cap_s, max(0.0, follower_eta - leader_eta))
        result.append((follower, ident, wait_s, code))
    return result

  def search(self, world, reasons):
    # 한 번의 이벤트 기반 재탐색이다. 실제 시뮬레이션 시각은 탐색 중 진행하지 않는다.
    started = time.perf_counter()
    self.cache, self.layers, self.rejection_examples = {}, [], []
    before_evals, before_rejects = self.evaluations, self.rejected
    scope = self.scope(world)
    # future_ids는 아직 본선에 진입하지 않은 대상 열차다.
    # active_ids는 현재 본선 운행 열차이며 청량리에 가까운 순서로 고정한다.
    future_ids = {i for i in scope if world.trains[i].entered is None}
    active_ids = [t.id for t in sorted(world.active(), key=front_order) if t.entered is not None and t.arrived is None]
    incumbent = Plan(list(world.order), dict(world.gates), dict(world.modes),
                     ws_waits={i: t.service.ws_wait_s for i, t in world.trains.items()
                               if t.service.ws_wait_s is not None},
                     loops={i: t.service.loop for i, t in world.trains.items()},
                     loop_waits={i: t.service.loop_wait_s for i, t in world.trains.items()})
    # 기존 계획도 같은 현재 상태에서 평가해 새 계획과 비교한다.
    self.stage = "incumbent"
    self.evaluate(world, incumbent, scope)
    beam = [incumbent]
    # 바깥 반복: 첫 출발 예정 열차 -> 다음 출발 예정 열차 순으로 계획을 확장한다.
    # 안쪽 반복: 현재 본선의 선두 열차 -> 후행 열차 순으로 속도 정책을 확장한다.
    # 어느 단계에서든 비용은 선택한 한 열차가 아닌 전체 대상 열차로 계산한다.
    # 출발 예정 열차가 없어도 현재 본선 열차의 속도 정책을 한 번 검토한다.
    stages = max(1, len(future_ids))
    for depth in range(stages):
      if future_ids:
        candidates = []
        self.stage = f"departure {depth + 1}/{len(future_ids)}"
        for plan in beam:
          remaining = [i for i in plan.order if i in future_ids]
          for ident in self.eligible(world, plan, depth, future_ids):
            original = remaining[depth]
            train = world.trains[ident]
            base = max(train.ready, world.t)
            # 기본 후보는 base+0, +5, +10, +15, +20초다. 화물은 base+0, +1, +3, +5, +10, +15분이다. 설정에서 간격·범위를 바꾼다.
            # gate는 출발을 보장하는 시각이 아니라 그 이전 진입을 막는 허용시각이다.
            c = self.config
            if train.service.kind == "FREIGHT":
              offsets = c.freight_departure_offsets_s
            else:
              offsets = range(0, c.departure_window_s + 1, c.departure_step_s)
            times = [base + offset for offset in offsets]
            times.append(max(base, plan.gates[ident]))
            # 기존 계획도 후보로 보존한다. 이미 합류 확정한 열차의 허용시각은 유지한다.
            if ident in world.committed():
              times = [plan.gates[ident]]
            for gate in sorted(set(times)):
              candidate = plan.copy()
              if ident != original:
                # 다른 접근 선로의 열차가 선택된 경우 이번 단계 위치 앞으로 옮긴다.
                candidate.order.remove(ident)
                candidate.order.insert(candidate.order.index(original), ident)
              candidate.gates[ident] = gate
              candidates.append(candidate)
        beam = self.prune(candidates, world, scope, self.stage)
      # 출발시각 후보를 먼저 가지치기한 뒤, 본선 운행 열차를 선두부터 검토한다.
      # 이번 출발 단계에 선택된 열차의 속도 정책도 마지막에 추가로 검토한다.
      # Beam마다 출발 열차가 다를 수 있어 해당 ID들을 중복 없이 모은다.
      speed_ids = list(active_ids)
      if future_ids and beam:
        for plan in beam:
          ident = [i for i in plan.order if i in future_ids][depth]
          if ident not in speed_ids:
            speed_ids.append(ident)
      for ident in speed_ids:
        if not beam:
          break
        self.stage = f"speed {depth + 1}: {ident}"
        candidates = []
        for plan in beam:
          for mode in ("timetable", "recover", "follow", "base"):
            # timetable: 기본 정책(FCFS와 같음). 예정 도착을 지키고 늦으면 최고속도로 회복한다.
            # 나머지는 기본 정책에서 벗어나는 판단이다.
            # recover: 지연에 비례해 회복 상한까지 올림(기본 45->90 km/h, observed_recovery면 구간 시간표 속도), follow: 선행 속도·폐색
            # 반환에 맞춤,
            # base: 기준 속도(45 km/h) 고정으로 늦게 들어가 뒤 열차에 자리를 내준다.
            # 여기서는 정책만 선택하며 실제 속도는 physics.py의 안전 제어가 제한한다.
            candidate = plan.copy()
            candidate.modes[ident] = mode
            candidates.append(candidate)
        beam = self.prune(candidates, world, scope, self.stage)
      if not beam:
        break
    options = list(beam)
    # 새 Beam이 기존 계획보다 나쁘면 기존 계획을 유지할 수 있다.
    # 이는 현재 상태에서의 예측 비용 비교이며 실제 하루 전체의 최적성을 보장하지 않는다.
    if math.isfinite(incumbent.score):
      options.append(incumbent)
    if not options:
      raise Unsafe("All beam candidates are infeasible: " + "; ".join(self.rejection_examples))
    best = min(options, key=plan_order)
    # 새 계획이 기존 계획보다 실제로 낫지 않으면 기존 계획을 유지한다.
    if math.isfinite(incumbent.score) and incumbent.score <= best.score + 1e-6:
      best = incumbent
    overtake_comparison = None
    overtaking = self.overtaking_candidates(world, best, scope)
    if overtaking:
      # 서빙고·왕십리까지의 영향이 기본 look-ahead 밖에 있을 수 있어, 조건을 만족하는 경우에만
      # 해당 열차가 목적지에 도착할 수 있는 긴 범위로 미사용/사용 비용을 한 번 비교한다.
      horizon = max(self.config.overtake_lookahead_s, self.config.lookahead_s)
      baseline_cost, baseline_error = self.predict(world, best, scope, horizon)
      feasible = []
      for candidate in overtaking:
        candidate_cost, error = self.predict(world, candidate, scope, horizon)
        if error is None and math.isfinite(candidate_cost):
          feasible.append((candidate_cost, candidate))
      chosen_cost, chosen_plan = min(feasible, default=(math.inf, None), key=lambda item: item[0])
      overtake_comparison = {"horizon_s": horizon,
                             "without_overtaking_cost": None if baseline_error else baseline_cost,
                             "with_overtaking_cost": None if not feasible else chosen_cost,
                             "selected": "with_overtaking" if chosen_plan is not None and
                             (baseline_error is not None or chosen_cost + 1e-6 < baseline_cost)
                             else "without_overtaking"}
      if overtake_comparison["selected"] == "with_overtaking":
        chosen_plan.score = best.score
        best = chosen_plan
    # 실제 진입 지연과 스케줄러가 선택한 추가 대기를 구별할 수 있도록 선택값을 기록한다.
    # base_s=max(이번 탐색 시각, 출발 준비시각)이고 offset_s=선택 허용시각-base_s다.
    # 이미 합류 확정한 열차의 과거 허용시각은 유지되므로 음수 offset도 가능하다.
    decisions = []
    for ident in best.order:
      if ident not in future_ids:
        continue
      base = max(world.t, world.trains[ident].ready)
      decisions.append({"train_id": ident, "base_s": base, "gate_s": best.gates[ident],
                        "offset_s": best.gates[ident] - base,
                        "previous_gate_s": incumbent.gates[ident],
                        "gate_changed": best.gates[ident] != incumbent.gates[ident],
                        "merge_committed": ident in world.committed()})
    previous_pending = [i for i in incumbent.order if world.trains[i].entered is None]
    selected_pending = [i for i in best.order if world.trains[i].entered is None]
    # 기본 정책에서 벗어난 판단만 모은다: 시간표 순서 변경, 준비 이후 추가 대기, timetable 외 속도 정책.
    timetable_pending = [i for i in world.order if world.trains[i].entered is None]
    timetable_pending = sorted(timetable_pending, key=lambda i: (world.trains[i].service.departure, i))
    deviations = []
    if selected_pending != timetable_pending:
      deviations.append({"kind": "order", "value": selected_pending, "timetable": timetable_pending})
    for item in decisions:
      if item["gate_s"] > max(item["base_s"], world.trains[item["train_id"]].ready) + 1e-6:
        deviations.append({"kind": "hold", "train_id": item["train_id"], "value": item["gate_s"] - item["base_s"]})
    for ident, wait in best.ws_waits.items():
      if ident not in incumbent.ws_waits:
        deviations.append({"kind": "overtake", "train_id": ident,
                           "value": {"station": "WS", "enabled": True, "wait_s": wait}})
    for ident, enabled in best.loops.items():
      if enabled != incumbent.loops.get(ident, False):
        deviations.append({"kind": "overtake", "train_id": ident,
                           "value": {"station": "SB", "enabled": enabled,
                                     "wait_s": best.loop_waits.get(ident, 0.0)}})
    for ident in scope:
      if best.modes[ident] != "timetable" and world.trains[ident].arrived is None:
        deviations.append({"kind": "speed", "train_id": ident, "value": best.modes[ident],
                           "predicted_delay_s": self.predicted_delay(world, world.trains[ident])})
    # 같은 판단이 다음 재탐색에서 유지되면 다시 세지 않고, 새로 내린 판단만 누적 기록한다.
    keys = set()
    for item in deviations:
      # hold는 진입 허용시각(현재 시각 + 대기)으로, 나머지는 값 그대로 같은 판단인지 비교한다.
      value = round(item["value"] + world.t) if item["kind"] == "hold" else json.dumps(item["value"])
      key = (item["kind"], item.get("train_id"), value)
      keys.add(key)
      if key not in self.last_deviation_keys:
        self.deviations.append(dict(item, time_s=world.t, reasons=reasons))
    self.last_deviation_keys = keys
    self.apply(world, best)
    self.search_count += 1
    self.last_update, self.last_horizon = world.t, scope
    self.pending_reasons.clear()
    # 짧은 위치 예측을 보관하고 reasons()에서 실제 관측과 비교한다.
    # 선택한 계획은 다음 재탐색까지 유지되며 매 단계 안전 제어는 계속 적용된다.
    forecast = world.clone()
    for _ in range(max(1, round(self.config.min_update_s / self.config.dt_s))):
      forecast.prepare()
      forecast.advance()
    self.last_prediction = {i: (forecast.t, forecast.trains[i].x) for i in scope}
    # 탐색 이유, 단계별 후보 수, 선택 순서·허용시각·속도 정책을 로그로 반환한다.
    record = {"time_s": world.t, "reasons": reasons, "cost": best.score,
              "incumbent_cost": incumbent.score if math.isfinite(incumbent.score) else None,
              "evaluations": self.evaluations - before_evals,
              "rejected": self.rejected - before_rejects,
              "wall_s": time.perf_counter() - started,
              "order": best.order, "gates": best.gates, "modes": best.modes,
              "ws_overtake_waits": best.ws_waits,
              "overtake_routes": {i: {"enabled": enabled, "wait_s": best.loop_waits.get(i, 0.0)}
                                  for i, enabled in best.loops.items()},
              "departure_decisions": decisions, "entry_order_changed": previous_pending != selected_pending,
              "deviations": deviations,
              "overtake_comparison": overtake_comparison,
              "previous_pending_order": previous_pending, "selected_pending_order": selected_pending,
              "layers": self.layers, "rejection_examples": self.rejection_examples}
    self.history.append(record)
    world.note("REPLAN", cost=best.score, evaluations=record["evaluations"], reasons=reasons)
    return record
