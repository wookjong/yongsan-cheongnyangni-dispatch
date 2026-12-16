"""열차 이동, 선로 점유·예약, 제동거리와 안전 검사.

위치 x는 열차 앞머리의 위치이며 열차마다 자기 경로(track.py) 위에서 잰다.
x=0은 공용 본선에 들어가는 역(용산, 수인분당은 왕십리)의 정지 위치이고, x<0은 출발 승강장이나 외부 접근 선로다.
선로 구간(Segment)은 id로 구분한다. 같은 id는 같은 선로이고, track.json conflicts에 묶인 구간은
두 열차가 동시에 잡을 수 없다.
"""
import copy
import math
from dataclasses import dataclass, field, replace

from .dwell import extra_dwell
from .track import TRACK_FILE, build_route, conflict_map, end_code, load_track, service_defaults, terminal_platform

EPS = 1e-6


class Unsafe(RuntimeError):
  pass


@dataclass
class Train:
  service: object
  ready: float
  spawn_at: float
  state: str = "PENDING"
  x: float = 0.0
  v: float = 0.0
  acceleration: float = 0.0
  entered: float | None = None
  arrived: float | None = None
  cleared: float | None = None
  dwell_until: float | None = None
  wait_s: float = 0.0
  stop_remaining: float = 0.0
  slow_events: list = field(default_factory=list)
  authority: float = 0.0
  blocked: bool = False
  blocking_train: str | None = None
  unblocked_s: float = 0.0
  target_kmh: float = 80.0
  base: float = 0.0  # x=0의 용산 기준 위치(m)
  next_stop: int = 0  # 아직 서지 않은 첫 중간 정차역 번호
  stop_until: float = -math.inf  # 중간역 정차가 끝나는 시각
  passed: tuple = ()  # 시간표 역(Path.timed)을 떠난(통과한) 실제 시각, 순서대로

  @property
  def id(self):
    return self.service.id

  @property
  def tail(self):
    return self.x - self.service.vehicle.length_m


def front_order(train):
  return -(train.x + train.base), train.service.departure, train.id


@dataclass(frozen=True)
class Path:
  """열차 한 대의 경로와 그 위의 주요 위치(x 기준)다."""
  route: object
  offset: float  # 경로 시작 -> 진입점(x=0) 거리
  merge: str  # 진입 역(YS, WS). 역마다 합류 토큰이 따로 있다.
  stops: tuple  # 중간 정차 위치
  dwells: tuple  # 중간역별 정차시간(서빙고·왕십리 대피선 대기 포함)
  timed: tuple  # 시간표 역 (위치, 예정시각, 정차 여부). 정차역은 예정 출발, 통과역은 통과 시각
  arrival_x: float  # 청량리 정지(회송은 통과) 위치
  end_x: float  # 경로 끝
  through: bool  # 청량리를 서지 않고 지나가는 열차(ITX 회송)
  terminal_s: float  # 청량리 정차 + 회차 시간
  ids: frozenset
  slow: tuple = ()  # 운전 목표 서행 구간 (시작 x, 끝 x, km/h)
  extras: tuple = ()  # 중간역별 실측 추가 정차시간(dwell.py). 시간표 추종 속도에는 넣지 않는다

  def legs(self, x, next_stop, end=None):
    # x에서 남은 정차 위치까지의 구간 거리 목록이다. 마지막은 end(기본 청량리)까지다.
    end = self.arrival_x if end is None else end
    marks = [x, *(s for s in self.stops[next_stop:] if s < end - 1e-6), end]
    return [max(0.0, b - a) for a, b in zip(marks, marks[1:])]

  def dwell_before(self, next_stop, end):
    # end 앞에 남은 중간역 정차시간의 합이다.
    return sum(d for s, d in zip(self.stops[next_stop:], self.dwells[next_stop:]) if s < end - 1e-6)

  def slow_time(self, x, end, speed):
    # x~end 안의 서행 구간을 speed(m/s) 대신 그 속도로 달려 더 걸리는 시간이다.
    return sum(max(0.0, min(end, hi) - max(x, lo)) * (3.6 / kmh - 1 / speed)
               for lo, hi, kmh in self.slow if speed * 3.6 > kmh)

  def depart_time(self, x):
    # 정차 위치 x의 예정 출발시각이다. 시각이 없으면 -inf(정차시간만 지키면 떠난다).
    return next((at for p, at, stop in self.timed if stop and p == x), -math.inf)


def leg_time(d, v0, cap, a, b, brake=True):
  """거리 d를 cap까지 가속 -> 순항 -> (brake면) 정지 제동으로 가장 빨리 달리는 시간이다."""
  if d <= 0:
    return 0.0
  if brake and v0 * v0 / (2 * b) >= d:
    return 2 * d / v0
  peak = math.sqrt((2 * a * b * d + b * v0 * v0) / (a + b)) if brake else math.sqrt(v0 * v0 + 2 * a * d)
  peak = max(v0, min(cap, peak))
  accel_d = (peak * peak - v0 * v0) / (2 * a)
  brake_d = peak * peak / (2 * b) if brake else 0.0
  return (peak - v0) / a + max(0.0, d - accel_d - brake_d) / peak + (peak / b if brake else 0.0)


def motion(v, target, dt, acceleration, braking):
  """한 단계(dt) 동안 목표속도까지 가감속한 뒤 그 속도로 달린 거리와 끝 속도다."""
  if target >= v:
    ramp = min(dt, (target - v) / acceleration)
    new_v = v + acceleration * ramp
    return v * ramp + 0.5 * acceleration * ramp * ramp + new_v * (dt - ramp), new_v
  ramp = min(dt, (v - target) / braking)
  new_v = max(0.0, v - braking * ramp)
  return v * ramp - 0.5 * braking * ramp * ramp + new_v * (dt - ramp), new_v


def stop_distance(v, braking, reaction, margin):
  return v * reaction + v * v / (2 * braking) + margin


class World:
  def __init__(self, services, config, incidents=(), track=None):
    self.config = config
    self.track = track or load_track(config.track_file or TRACK_FILE)
    self.conflicts = conflict_map(self.track)
    # Segment마다 함께 볼 자원(자기 자신 + 진로 충돌 Segment)이다. owner()가 매번 만들지 않게 미리 둔다.
    self.near = {key: (key, *others) for key, others in self.conflicts.items()}
    services = [self.resolve(s) for s in services]
    self.paths = {s.id: self.make_path(s) for s in services}
    extra = {}
    for item in incidents:
      if item["kind"] == "departure":
        extra[item["train_id"]] = extra.get(item["train_id"], 0) + item["duration_s"]
    self.trains = {}
    for service in services:
      ready = service.departure + service.departure_delay_s + extra.get(service.id, 0)
      path, v = self.paths[service.id], service.vehicle
      # 접근 선로가 있는 열차는 그 시작에서 출현해 통과 속도로 진입점까지 오는 시간만큼 먼저 나온다.
      lead = leg_time(path.offset, self.start_speed(service) / 3.6, service.pass_speed_kmh / 3.6,
                      v.acceleration_mps2, v.braking_mps2, False) if service.approach else 0
      x = -path.offset if service.approach else 0.0
      self.trains[service.id] = Train(service, ready, ready - lead, x=x,
                                      base=self.track["stations"][path.merge][1] * 1000)
    self.t = min(t.spawn_at for t in self.trains.values())
    self.start = self.t
    self.order = [s.id for s in services]
    self.gates = {s.id: self.trains[s.id].ready for s in services}
    self.planned = {}
    # 기본 속도 정책은 시간표 추종이다. 지연이 없으면 예정 시각에 맞춰 달리고, 늦으면 최고속도까지 올린다.
    self.modes = {s.id: "timetable" for s in services}
    self.tokens = {}  # 진입 역 -> 합류를 확정한 열차
    self.occupied = {}
    self.reserved = {}
    self.events = []
    self.incidents = [dict(i) for i in incidents if i["kind"] != "departure"]
    self.triggered = set()
    self.prediction = False
    self.entry_sequence = []
    self.step_count = 0
    self.audit_count = 0
    self.settled = False  # resources() 뒤로 위치·상태가 바뀌지 않았는지 여부

  def resolve(self, service):
    # 비어 있는 출발 선로·접근 선로·정차역·정차시간을 track.json의 종류별 기본값으로 채운다.
    values = {k: v for k, v in service_defaults(self.track, service.kind).items()
              if getattr(service, k, None) is None}
    if "stops" in values:
      values["stops"] = tuple(values["stops"])
    resolved = replace(service, **values)
    # 왕십리 대피(ws_wait_s)는 운행 중 추월로만 정한다. 추월을 끄면 없앤다. 시간표의 서빙고 대피는 그대로 둔다.
    if not self.config.allow_overtake or not self.config.allow_ws_overtake:
      resolved = replace(resolved, ws_wait_s=None, ws_yield_to=())
    return resolved

  def make_path(self, s):
    t = self.track
    route = build_route(t, s.kind, s.origin, s.approach, s.loop, s.platform, ws_loop=s.ws_wait_s is not None)
    merge = next((c for c, m in t["merges"].items() if s.origin == m["branch"]), next(iter(t["stations"])))
    platform = s.platform or terminal_platform(t, s.kind)
    through = s.kind in t["terminal"]["through"]
    offset = route.stops[merge]
    codes = [c for c in s.stops if c in route.stops and route.stops[c] > offset]
    loop_wait = {"SB": s.loop_wait_s if s.loop else 0, "WS": s.ws_wait_s or 0}
    stops = tuple(route.stops[c] - offset for c in codes)
    dwells = tuple(s.dwell_s + loop_wait.get(c, 0) for c in codes)
    # 역별 시간표 시각: 정차역은 예정 출발, 통과역은 통과 시각이다. 청량리(도착)는 arrival로 따로 본다.
    end = end_code(t, platform)
    timed = tuple(sorted((route.stops[c] - offset, at, c in codes) for c, at in s.times
                         if c in route.stops and offset < route.stops[c] < route.stops[end]))
    info = t["turnbacks"].get(platform) or t["terminal"]["platforms"][platform]
    terminal = 0 if through else s.terminal_dwell_s + info.get("turn_s", 0)
    # 통과 열차의 청량리 시각은 승강장 길이(platform_length_m) 끝에서 잰다. 길게 둔 선로(3번선)의 끝이 아니다.
    extra = info.get("length_m", t["platform_length_m"]) - t["platform_length_m"]
    arrival = route.stops[end] - offset - (extra if through else 0)
    slow = tuple((route.stops[z["station"]] - offset, route.stops[z["station"]] - offset + z["length_m"], z["kmh"])
                 for z in t.get("slow_zones", ())
                 if s.kind in z["kinds"] and route.stops.get(z["station"], -1) >= offset)
    extras = tuple(extra_dwell(s.kind, c) if self.config.observed_dwell else 0 for c in codes)
    return Path(route, offset, merge, stops, dwells, timed, arrival,
                route.length_m - offset, through, terminal, frozenset(x.id for x in route.segments), slow, extras)

  def start_speed(self, service):
    # 접근 선로 시작 속도(km/h)다. 서울역처럼 정해져 있으면 그 값, 없으면 열차의 통과 속도다.
    start = self.track["approaches"][service.approach].get("start_kmh") if service.approach else None
    return service.pass_speed_kmh if start is None else start

  def clone(self):
    result = copy.copy(self)
    result.paths = dict(self.paths)
    result.trains = {}
    for ident, train in self.trains.items():
      other = copy.copy(train)
      other.slow_events = list(train.slow_events)
      result.trains[ident] = other
    result.order = list(self.order)
    result.gates = dict(self.gates)
    result.modes = dict(self.modes)
    result.planned = self.planned
    result.occupied = dict(self.occupied)
    result.reserved = dict(self.reserved)
    result.triggered = set(self.triggered)
    result.tokens = dict(self.tokens)
    result.entry_sequence = list(self.entry_sequence)
    result.events = []
    result.prediction = True
    return result

  def set_ws_route(self, ident, wait_s, yield_to=()):
    # 운행 중 왕십리 대피선 사용 여부를 바꾼다(None이면 본선). yield_to의 열차가 왕십리를 지날 때까지 기다린다.
    train = self.trains[ident]
    train.service = replace(train.service, ws_wait_s=wait_s, ws_yield_to=tuple(yield_to))
    self.paths[ident] = self.make_path(train.service)

  def set_overtake_route(self, ident, enabled, wait_s=0.0, yield_to=()):
    # 운행 중 서빙고 대피선 사용 여부를 바꾼다. yield_to의 열차가 서빙고를 지날 때까지 대피선에서 기다린다.
    train = self.trains[ident]
    service = replace(train.service, loop=enabled, loop_wait_s=wait_s if enabled else 0.0,
                      yield_to=() if not enabled else (*train.service.yield_to, *yield_to))
    train.service = service
    self.paths[ident] = self.make_path(service)

  def note(self, kind, ident="", **details):
    if self.prediction:
      return
    self.events.append({"time_s": round(self.t, 3), "event": kind, "train_id": ident, **details})

  def active(self):
    return sorted((t for t in self.trains.values() if t.state not in ("PENDING", "DONE")), key=front_order)

  def unfinished(self, merge=None):
    return [ident for ident in self.order if self.trains[ident].entered is None and
            merge in (None, self.paths[ident].merge)]

  def committed(self):
    return set(self.tokens.values())

  def remaining_m(self, train):
    return self.paths[train.id].arrival_x - train.x

  def span(self, train, lo, hi):
    # 열차 경로에서 x 구간 [lo, hi]에 걸친 Segment id 목록이다.
    path = self.paths[train.id]
    route = path.route
    return route.ids[route.index(lo + path.offset):route.index(hi + path.offset) + 1]

  def body(self, train, x=None):
    if x is None:
      x = train.x
    return set(self.span(train, x - train.service.vehicle.length_m + EPS, x - EPS))

  def owner(self, key, ident):
    # key 또는 그와 진로가 충돌하는 Segment를 점유·예약한 다른 열차다.
    for table in (self.occupied, self.reserved):
      for k in self.near.get(key, (key,)):
        if table.get(k, ident) != ident:
          return table[k]
    return None

  def resources(self):
    occupancy = {}
    for train in self.active():
      for key in self.body(train):
        if key in occupancy and occupancy[key] != train.id:
          raise Unsafe(f"t={self.t:.3f}: block collision {key}: {train.id}/{occupancy[key]}")
        occupancy[key] = train.id
    for key, owner in occupancy.items():
      for other in self.conflicts.get(key, ()):
        if occupancy.get(other, owner) != owner:
          raise Unsafe(f"t={self.t:.3f}: route conflict {key}/{other}: {owner}/{occupancy[other]}")
    for key, owner in self.occupied.items():
      if occupancy.get(key) != owner:
        if self.reserved.get(key) == owner:
          self.reserved.pop(key)
        self.note("BLOCK_RELEASE", owner, block=key)
    self.occupied = occupancy
    self.reserved = {key: owner for key, owner in self.reserved.items()
                     if self.trains[owner].state != "DONE"}
    self.settled = True

  def free_for(self, key, ident):
    return self.owner(key, ident) is None

  def spawn(self):
    for ident in self.order:
      train = self.trains[ident]
      if train.state != "PENDING" or self.t + EPS < train.spawn_at:
        continue
      # 같은 출발 선로의 열차는 시간표 순서대로만 나타난다.
      previous = self.order[:self.order.index(ident)]
      same_lane = [self.trains[p] for p in previous if self.trains[p].service.lane == train.service.lane]
      if any(t.state == "PENDING" for t in same_lane):
        continue
      stopped = not train.service.approach
      v = 0.0 if stopped else self.start_speed(train.service) / 3.6
      # 승강장에서 출발하는 열차는 같은 선로의 앞 열차가 본선에 들어간 뒤에야 승강장에 나타난다.
      if stopped and any(t.entered is None for t in same_lane):
        continue
      b = train.service.vehicle.braking_mps2
      reach = train.x + stop_distance(v, b, self.config.reaction_s, self.config.safety_margin_m)
      keys = self.span(train, train.x - train.service.vehicle.length_m, reach)
      if any(not self.free_for(k, ident) for k in keys):
        continue
      train.v, train.state = v, "APPROACH"
      self.note("APPROACH", ident)
      self.resources()

  def inject(self):
    if self.prediction:
      return
    for item in self.incidents:
      if item["event_id"] in self.triggered:
        continue
      train = self.trains[item["train_id"]]
      if train.entered is None or train.arrived is not None:
        continue
      due = self.t >= item["at_time"] if "at_time" in item else train.x >= item["at_position_m"]
      if not due:
        continue
      self.triggered.add(item["event_id"])
      if item["kind"] == "stop":
        train.stop_remaining += item["duration_s"]
      else:
        train.slow_events.append((self.t + item["duration_s"], item["speed_kmh"]))
      self.note("INCIDENT", train.id, incident_kind=item["kind"], duration_s=item["duration_s"])

  def prepare(self):
    self.events = []
    # 예측 중에는 advance() 끝에서 막 정리한 점유를 다시 계산하지 않는다(결과가 같다).
    if not (self.prediction and self.settled):
      self.resources()
    self.spawn()
    self.inject()

  def claim_merge(self):
    # 진입 역(용산, 왕십리 수인분당)마다 계획 순서의 다음 열차 하나만 합류를 확정한다.
    for merge in sorted({p.merge for p in self.paths.values()} - set(self.tokens)):
      pending = self.unfinished(merge)
      if not pending:
        continue
      train = self.trains[pending[0]]
      if train.state != "APPROACH":
        continue
      travel = max(0, -train.x) / max(train.v, 1.0)
      gate = max(train.ready, self.gates.get(train.id, train.ready))
      if gate > self.t + travel + self.config.dt_s:
        continue
      # 달려오는 열차는 제동거리만큼 본선을 비울 수 있을 때 합류를 확정한다.
      b = train.service.vehicle.braking_mps2
      reach = max(1.0, stop_distance(train.v, b, self.config.reaction_s, self.config.safety_margin_m))
      # 접근 선로가 긴 열차(서울역 KTX)는 진입점 앞에서 제동을 시작해야 할 거리에 와서야 확정한다.
      # 멀리서 미리 확정하면 접근하는 몇 분 동안 같은 역의 다른 열차가 진입하지 못한다.
      if -train.x > reach + self.config.block_length_m:
        continue
      if all(self.free_for(k, train.id) for k in self.span(train, EPS, reach)):
        self.tokens[merge] = train.id
        self.note("MERGE_COMMIT", train.id)

  def authority_for(self, train):
    c = self.config
    path = self.paths[train.id]
    route, front = path.route, train.x + path.offset
    top = min(c.line_speed_kmh, train.service.vehicle.max_speed_kmh) / 3.6
    b = train.service.vehicle.braking_mps2
    horizon = stop_distance(top, b, c.reaction_s + c.dt_s, c.safety_margin_m) + c.block_length_m
    train.blocking_train = None
    # 정차 중(중간역 정차, 장애 정차)인 열차는 앞 진로를 미리 잡지 않는다. 출발 직전 단계에 다시 예약한다.
    # 잡아 두면 서빙고·왕십리 대피선 열차가 분기기를 막아 본선 열차가 앞지르지 못한다.
    if train.v < EPS and (self.t + c.dt_s < train.stop_until - EPS or train.stop_remaining > c.dt_s):
      train.authority = train.x
      return train.authority
    first = route.index(front + EPS)
    endpoint = route.starts[first]
    for i in range(first, len(route.segments)):
      if route.starts[i] >= front + horizon:
        break
      key = route.segments[i].id
      # 진입점 너머(공용 본선)는 합류를 확정한 열차만 예약한다.
      if route.starts[i] >= path.offset - EPS and train.entered is None and self.tokens.get(path.merge) != train.id:
        pending = self.unfinished(path.merge)
        train.blocking_train = pending[0] if pending and pending[0] != train.id else self.owner(key, train.id)
        break
      if not self.free_for(key, train.id):
        train.blocking_train = self.owner(key, train.id)
        break
      self.reserved[key] = train.id
      endpoint = route.starts[i + 1]
    else:
      # 경로 끝(청량리 승강장 끝, 회송은 출구 구간 끝)까지 비었으면 더 막는 것이 없다.
      # 정차 열차는 proposed_motion의 정지 위치 제약으로 승강장 끝에 선다.
      endpoint = math.inf
    train.authority = endpoint - path.offset
    return train.authority

  def hold_for_yield(self, train):
    # 대피선에 선 열차는 먼저 보내기로 한 열차가 그 역을 떠날 때까지 정차를 늘린다(그 역에 서는 열차면 출발까지).
    # 서빙고는 yield_to(시간표 sb_yield 또는 FCFS 추월), 왕십리는 ws_yield_to(FCFS 추월)를 본다.
    # 시간표에 없는 열차(일부 시간대만 돌릴 때)는 기다리지 않는다.
    if train.v > EPS:
      return
    def at(ident, code):
      path = self.paths[ident]
      return path.route.stops.get(code, -1) - path.offset

    for code, others in (("SB", train.service.yield_to), ("WS", train.service.ws_yield_to)):
      waiting = [i for i in others if i in self.trains and self.trains[i].state != "DONE" and
                 self.trains[i].x < at(i, code) + EPS]
      if waiting and train.x == at(train.id, code):
        # 다음 단계까지 정차로 둔다(authority_for가 정차 중인 열차의 앞 진로를 잡지 않게).
        train.stop_until = max(train.stop_until, self.t + 2 * self.config.dt_s)

  def entry_speed(self, train):
    # 진입점(x=0)을 지나는 계획 속도(m/s)다. 출발역에 서 있다 출발하면 0이다.
    return train.service.pass_speed_kmh / 3.6 if train.service.approach else 0.0

  def held(self, train):
    # 남은 외부 정차시간과 지금 서 있는 중간역의 남은 정차시간이다.
    return train.stop_remaining + max(0.0, train.stop_until - self.t)

  def start_state(self, train, entry):
    # 남은 시간 계산의 시작 상태(위치, 속도, 다음 정차역 번호, 남은 정차시간)다.
    # entry면 진입점에서 막 출발한다고 본다.
    if entry:
      return 0.0, self.entry_speed(train), 0, 0.0
    return train.x, train.v, train.next_stop, self.held(train)

  def remaining_estimate(self, train, speed_kmh=None, entry=False):
    # speed_kmh로 순항할 때 청량리까지 남은 시간 추정이다. 중간역마다 가감속 손실과 정차시간을 더한다.
    # entry면 진입점에서 출발한다고 보고 처음부터 계산한다.
    c, path = self.config, self.paths[train.id]
    speed = (speed_kmh or c.base_speed_kmh) / 3.6
    x, v, nxt, held = self.start_state(train, entry)
    legs = path.legs(x, nxt)
    n = len(legs) - 1
    a, b = train.service.vehicle.acceleration_mps2, train.service.vehicle.braking_mps2
    cruise = sum(legs) / speed
    acceleration_loss = max(0, speed - v) ** 2 / (2 * a * speed) + n * speed / (2 * a)
    braking_loss = (n + (not path.through)) * speed / (2 * b)
    stops = sum(path.dwells[nxt:]) + sum(path.extras[nxt:])
    return cruise + acceleration_loss + braking_loss + stops + held + path.slow_time(x, path.arrival_x, speed)

  def minimum_time(self, train, speed_kmh=None, end=None, entry=False):
    """최고속도(또는 speed_kmh)까지 가속 -> 순항 -> 정지 제동을 남은 정차역마다 반복해 가장 빨리 달리는 시간이다.

    짧은 거리에서는 최고속도에 닿기 전에 제동하는 삼각형 속도 곡선을 쓴다. 중간역 정차와 남은 외부 정차시간을 더한다.
    end를 주면 그 위치(중간역)까지, 정차역이면 그 역 정차를 마치고 떠날 때까지의 시간이다. entry면 진입점에서 출발한다고 본다.
    """
    c, path = self.config, self.paths[train.id]
    cap = (speed_kmh or min(c.line_speed_kmh, train.service.vehicle.max_speed_kmh)) / 3.6
    a, b = train.service.vehicle.acceleration_mps2, train.service.vehicle.braking_mps2
    x, v0, nxt, held = self.start_state(train, entry)
    stop = end is None or end in path.stops
    end = path.arrival_x if end is None else end
    legs = path.legs(x, nxt, end)
    here = path.stops.index(end) if end in path.stops else -1
    total = held + path.dwell_before(nxt, end) + (path.dwells[here] if here >= nxt else 0)
    total += sum(e for s, e in zip(path.stops[nxt:], path.extras[nxt:]) if s < end + 1e-6)
    for i, d in enumerate(legs):
      last = i == len(legs) - 1
      total += leg_time(d, v0, cap, a, b, brake=not last or (stop and not (path.through and end == path.arrival_x)))
      v0 = 0.0
    return total + path.slow_time(x, end, cap)

  @staticmethod
  def cruise_speed(d, v0, left, a, b, n=0):
    """거리 d를 left초 안에 달리는 가장 낮은 순항속도(m/s)다. 불가능하면 inf를 반환한다.

    remaining_estimate(v) <= left 를 v에 대한 이차부등식으로 풀어 반복 계산 없이 구한다.
    n은 중간 정차 횟수이며, 정차마다 가감속 손실 v/(2a) + v/(2b)가 v에 비례해 더해진다.
    """
    best = math.inf
    stop = n * (1 / (2 * a) + 1 / (2 * b))
    # 가속이 필요한 속도(v >= v0): d/v + (v-v0)^2/(2av) + v/(2b) + stop*v <= left
    # 감속만 필요한 속도(v < v0): d/v + v/(2b) + stop*v <= left
    for qa, qb, qc, lo, hi in ((1 / (2 * a) + 1 / (2 * b) + stop, -v0 / a - left, d + v0 * v0 / (2 * a), v0, math.inf),
                               (1 / (2 * b) + stop, -left, d, 0.0, v0)):
      disc = qb * qb - 4 * qa * qc
      if disc < 0:
        continue
      root = (-qb - math.sqrt(disc)) / (2 * qa)
      high_root = (-qb + math.sqrt(disc)) / (2 * qa)
      # 부등식을 만족하는 구간 [root, high_root]와 이 경우의 속도 범위가 겹치는 가장 작은 값이다.
      candidate = max(root, lo)
      if candidate <= min(high_root, hi) and candidate > 0:
        best = min(best, candidate)
    return best

  def planned_speed(self, train):
    # 시간표 구간(진입점 -> 시간표 역들 -> 청량리)마다 시간표대로 달릴 때의 순항속도(m/s)다.
    # (구간 끝 위치, 속도) 목록으로 열차마다 한 번 계산하고, 지금 위치의 구간 값을 돌려준다.
    if train.id not in self.planned:
      s, path = train.service, self.paths[train.id]
      a, b = s.vehicle.acceleration_mps2, s.vehicle.braking_mps2
      x0, t0, v0, nxt, speeds = 0.0, s.departure, self.entry_speed(train), 0, []
      for x, at, stop in (*path.timed, (path.arrival_x, s.arrival, True)):
        # 정차역은 예정 출발에서 정차시간을 뺀 시각에 닿아야 한다. 사이에 시각 없는 정차역이 있으면 그 정차를 뺀다.
        here = path.dwells[path.stops.index(x)] if stop and x in path.stops else 0
        legs = path.legs(x0, nxt, x)
        speed = self.cruise_speed(sum(legs), v0, at - here - t0 - path.dwell_before(nxt, x), a, b, len(legs) - 1)
        speeds.append((x, speed))
        while nxt < len(path.stops) and path.stops[nxt] <= x + 1e-6:
          nxt += 1
        # 다음 구간은 정차역이면 정지 출발, 통과역이면 이 구간 속도로 지나간다고 본다.
        x0, t0, v0 = x, at, 0.0 if stop else (speed if math.isfinite(speed) else v0)
      self.planned[train.id] = speeds
    return next((v for x, v in self.planned[train.id] if x > train.x + 0.02), self.planned[train.id][-1][1])

  def recovery_limit(self, train):
    # 기본 정책(timetable)에서 늦은 열차가 낼 수 있는 최고 순항속도(km/h)다.
    # recovery_speed_kmh와 지금 달리는 시간표 구간의 시간표 속도 중 큰 값이다(역마다 배정 시간이 달라 구간별로 본다).
    c = self.config
    cap = min(c.line_speed_kmh, train.service.vehicle.max_speed_kmh)
    # 실측 보정(observed_recovery)은 역 사이 구간에만 쓴다. 진입점(용산) 앞 접근 선로에는 시간표 구간이 없어
    # 첫 구간(용산->이촌) 속도를 쓰면 서울역 화물·KTX가 용산에 늦게 들어간다.
    floor = 0 if c.observed_recovery and train.x >= 0 else c.recovery_speed_kmh
    return min(cap, max(floor, self.planned_speed(train) * 3.6))

  def schedule_speed(self, train):
    """다음 시간표 시각점(역별 시각이 없으면 청량리 예정 도착, 여유 schedule_margin_s 포함)을 지키는 가장 낮은 순항속도(km/h)를 구한다.

    늦어서 예정 시각을 지킬 수 없으면 회복 상한까지만 올린다. 회복 상한은 recovery_speed_kmh와
    지금 시간표 구간(역 사이)을 시간표대로 달리는 속도 중 큰 값이다(실측: 이 구간에서는 지연을 거의 회복하지 않는다).
    시간표보다 앞서 있으면 schedule_min_speed_kmh 아래로는 늦추지 않는다.
    """
    c = self.config
    recovery = self.recovery_limit(train) / 3.6
    low = min(c.schedule_min_speed_kmh / 3.6, recovery)
    path = self.paths[train.id]
    # 정차역은 예정 출발에서 정차시간을 뺀 시각에 닿으면 된다.
    # 접근 선로를 달리는 열차(서울역 KTX·화물)는 먼저 진입점(용산)을 예정 시각에 지난다.
    points = ((0.0, train.service.departure, False), *path.timed)
    end, due = next(((x, at - (path.dwells[path.stops.index(x)] if stop else 0)) for x, at, stop in points
                     if x > train.x + 0.02), (path.arrival_x, train.service.arrival))
    legs = path.legs(train.x, train.next_stop, end)
    n = len(legs) - 1
    left = due - c.schedule_margin_s - self.t - self.held(train) - path.dwell_before(train.next_stop, end)
    best = self.cruise_speed(sum(legs), train.v, left, train.service.vehicle.acceleration_mps2,
                             train.service.vehicle.braking_mps2, n)
    return max(low, min(best, recovery)) * 3.6

  def recovery_speed(self, train, cap):
    # recover·follow 정책의 상한(km/h)이다. 지연에 비례해 기준 속도에서 cap까지 올린다.
    c = self.config
    delay = max(0.0, self.t + self.remaining_estimate(train) - train.service.arrival)
    if train.entered is not None:
      delay = max(delay, train.entered - train.service.departure)
    # observed_recovery면 기준 속도 대신 지금 구간의 시간표 속도에서 시작한다.
    start = min(cap, self.recovery_limit(train)) if c.observed_recovery else c.base_speed_kmh
    return min(cap, start + (cap - start) * min(1.0, delay / c.recovery_full_delay_s))

  def target_speed(self, train):
    # 속도 정책별 목표속도(km/h)다. 시간표 추종 속도와 회복 속도는 그 정책일 때만 계산한다.
    c = self.config
    capped = c.observed_recovery and not c.beam_line_speed
    cap = self.recovery_limit(train) if capped else min(c.line_speed_kmh, train.service.vehicle.max_speed_kmh)
    mode = self.modes.get(train.id, "timetable")
    leaders = []
    if mode == "follow":
      # 앞 열차는 이 열차 경로 위에 앞머리가 있는 가장 가까운 열차다.
      ahead = self.paths[train.id].ids
      leaders = [t for t in self.active() if t.id != train.id and position(t) > position(train) and
                 self.span(t, t.x - EPS, t.x - EPS)[0] in ahead]
    if mode == "base":
      target = c.base_speed_kmh
    elif mode == "recover":
      target = self.recovery_speed(train, cap)
    elif leaders:
      leader = min(leaders, key=position)
      # 앞 열차가 지금 속도로 후미 구간을 비우는 시각을 추정한다.
      route, rear = self.paths[leader.id].route, leader.tail + self.paths[leader.id].offset
      boundary = route.starts[route.index(rear) + 1]
      release_s = (boundary - rear) / max(leader.v, 1)
      gap = max(0, train.authority - train.x - c.safety_margin_m)
      target = min(self.recovery_speed(train, cap), max(10, gap / max(release_s, 1) * 3.6), max(10, leader.v * 3.6))
    else:
      # 시간표 추종 정책이거나, follow인데 앞 열차가 없으면 시간표 추종 속도를 쓴다.
      target = self.schedule_speed(train)
    if train.entered is None:
      gate = max(train.ready, self.gates.get(train.id, train.ready))
      if gate > self.t and train.x < -EPS:
        target = min(target, max(0, -train.x / (gate - self.t) * 3.6))
      if train.x >= -EPS and gate > self.t + EPS:
        target = 0
    # 청량리에 선 열차는 승강장을 비울 때까지, 중간역에 선 열차는 정차시간 동안 서 있다.
    if train.arrived is not None and not self.paths[train.id].through:
      target = 0
    if self.t < train.stop_until - EPS:
      target = 0
    train.slow_events = [(end, cap) for end, cap in train.slow_events if end > self.t]
    for _, slow_cap in train.slow_events:
      target = min(target, slow_cap)
    if train.stop_remaining > EPS:
      target = 0
    # 서행 구간 안에서는 그 속도, 앞에서는 구간 시작에서 그 속도가 되게 줄인다.
    for start, end, kmh in self.paths[train.id].slow:
      if train.x < end:
        gap = max(0.0, start - train.x)
        target = min(target, 3.6 * math.sqrt((kmh / 3.6) ** 2 + 2 * train.service.vehicle.braking_mps2 * gap))
    return max(0, min(target, cap))

  def proposed_motion(self, train, authority, target):
    c = self.config
    a, b = train.service.vehicle.acceleration_mps2, train.service.vehicle.braking_mps2
    margin = min(c.safety_margin_m, max(0, authority - train.x))
    station = self.stop_point(train)
    gate = max(train.ready, self.gates.get(train.id, train.ready))
    gate_closed = train.entered is None and self.t + c.dt_s < gate - EPS
    dt, x0, v0, reaction = c.dt_s, train.x, train.v, c.reaction_s

    def admissible(value):
      dx, v = motion(v0, value, dt, a, b)
      x = x0 + dx
      envelope = x + v * reaction + v * v / (2 * b) + margin
      early = gate_closed and x > EPS
      # 정지 위치가 이동권한 안에 있으면 그 정지 위치가 제동 목표다(권한 끝 = 승강장 끝이어도 설 수 있다).
      covered = envelope <= authority + EPS or station <= authority + EPS
      return covered and x + v * v / (2 * b) <= station + EPS and not early

    # 최대 상용제동으로도 이동권한 안에 멈출 수 없는 후보는 바로 버린다.
    if not admissible(0):
      raise Unsafe(f"t={self.t:.3f}: {train.id} cannot brake before authority/station ({authority:.1f})")
    upper = target / 3.6
    if not admissible(upper):
      lower = 0.0
      for _ in range(18):
        middle = (lower + upper) / 2
        if admissible(middle):
          lower = middle
        else:
          upper = middle
      upper = lower
    dx, speed = motion(train.v, upper, c.dt_s, a, b)
    return train.x + dx, speed

  def locked_routes(self):
    # 접근 쇄정: 지난 단계에 예약한 구간 중 그 열차가 이제 제동해도 앞에 설 수 없는 구간은 계속 그 열차 것이다.
    # 없으면 앞에 서 있던 열차(서빙고 대피선 등)가 먼저 계산되어, 달려오는 열차가 이미 잡은 분기기를 빼앗는다.
    c, locked = self.config, {}
    for key, ident in self.reserved.items():
      train = self.trains[ident]
      path = self.paths[ident]
      # 서 있는 열차는 언제든 설 수 있으니 잠그지 않는다(대피선에 선 열차가 출구 분기기를 계속 막지 않게).
      if train.state == "DONE" or train.v < EPS or key not in path.ids:
        continue
      start = path.route.starts[path.route.ids.index(key)] - path.offset
      reach = stop_distance(train.v, train.service.vehicle.braking_mps2, c.reaction_s + c.dt_s, c.safety_margin_m)
      if start < train.x + reach:
        locked[key] = ident
    return locked

  def advance(self):
    c = self.config
    self.settled = False
    self.reserved = {**self.locked_routes(), **self.occupied}
    self.claim_merge()
    active = self.active()
    proposals = {}
    constraints = {}
    for train in active:
      self.hold_for_yield(train)
      authority = self.authority_for(train)
      target = self.target_speed(train)
      train.target_kmh = target
      new_x, new_v = self.proposed_motion(train, authority, target)
      proposals[train.id] = (new_x, new_v)
      if not self.prediction and train.blocking_train is not None and train.arrived is None:
        free_x, _ = self.proposed_motion(train, math.inf, target)
        constraints[train.id] = free_x - new_x > 0.02
      self.validate_motion(train, new_x, new_v)
    # 이동을 확정하기 전에 점유 중복과 추월이 없는지 따로 검사한다.
    bodies = {}
    for train in active:
      x, v = proposals[train.id]
      for key in self.body(train, x):
        if key in bodies and bodies[key] != train.id:
          raise Unsafe(f"t={self.t:.3f}: predicted block collision {key}")
        bodies[key] = train.id
    # 같은 역에서 진입한 열차끼리는 진입 순서를 지킨다. 서빙고·왕십리 대피선에 들어가는 열차는 뒤 열차가 앞지를 수 있고,
    # 청량리 다른 승강장처럼 갈라진 선로에 있는 열차끼리는 비교하지 않는다.
    for merge in {p.merge for p in self.paths.values()}:
      entered = [self.trains[i] for i in self.entry_sequence
                 if self.trains[i].state != "DONE" and self.paths[i].merge == merge]
      for leader, follower in zip(entered, entered[1:]):
        x = proposals[follower.id][0]
        path = self.paths[leader.id]
        if self.span(follower, x - EPS, x - EPS)[0] not in path.ids:
          continue
        # A planned siding cannot authorize a change of order upstream of it.
        if any(loop["loop"] in path.ids and
               leader.x >= path.route.stops[code] - path.offset - self.track["platform_length_m"] - EPS
               for code, loop in self.track["loops"].items()):
          continue
        if x > proposals[leader.id][0] - leader.service.vehicle.length_m + EPS:
          raise Unsafe(f"t={self.t:.3f}: predicted overtake {follower.id}/{leader.id}")
    for train in active:
      x, v = proposals[train.id]
      previous_x, previous_v = train.x, train.v
      train.x, train.v = x, v
      train.acceleration = (v - previous_v) / c.dt_s
      if not self.prediction:
        blocked = constraints.get(train.id, False)
        if blocked:
          train.unblocked_s = 0
          if not train.blocked:
            kind = "CATCH_UP" if train.entered is not None else "ENTRY_BLOCKED"
            self.note(kind, train.id, blocking_train=train.blocking_train)
          train.blocked = True
        elif train.blocked:
          train.unblocked_s += c.dt_s
          if train.unblocked_s >= 3:
            train.blocked = False
            self.note("CONSTRAINT_CLEARED", train.id)
      if v < 0.05:
        train.wait_s += c.dt_s
        if train.stop_remaining > EPS:
          train.stop_remaining = max(0, train.stop_remaining - c.dt_s)
          if train.stop_remaining == 0:
            self.note("INCIDENT_END", train.id)
      path = self.paths[train.id]
      if train.entered is None and x > EPS:
        if self.tokens.get(path.merge) != train.id:
          raise Unsafe(f"Uncommitted merge: {train.id}")
        # 진입 시각은 한 단계 안에서 보간한다.
        fraction = 0 if previous_x >= -EPS else min(1, -previous_x / max(x - previous_x, EPS))
        train.entered = self.t + c.dt_s * fraction
        if train.entered + 0.01 < max(train.ready, self.gates[train.id]):
          raise Unsafe(f"Early entry: {train.id}")
        train.state = "RUNNING"
        self.entry_sequence.append(train.id)
        del self.tokens[path.merge]
        self.note("ENTRY", train.id, actual_time_s=train.entered)
      if train.next_stop < len(path.stops) and x >= path.stops[train.next_stop] - 0.02 and v < 0.05:
        train.x, train.v = path.stops[train.next_stop], 0.0
        dwell = path.dwells[train.next_stop] + path.extras[train.next_stop]
        train.stop_until = max(self.t + c.dt_s + dwell, path.depart_time(train.x) + path.extras[train.next_stop])
        train.next_stop += 1
        self.note("STOP", train.id, position_m=train.x)
      # 시간표 역을 떠나거나 통과한 시각을 기록한다(정차역은 출발, 통과역은 통과 시각).
      if len(train.passed) < len(path.timed) and train.x > path.timed[len(train.passed)][0] + 0.02:
        train.passed += (self.t + c.dt_s,)
      if train.arrived is None and x >= path.arrival_x - 0.02 and (path.through or v < 0.05):
        if not path.through:
          train.x, train.v, train.state = path.arrival_x, 0.0, "DWELL"
        train.arrived = self.t + c.dt_s
        train.dwell_until = train.arrived + path.terminal_s
        self.note("ARRIVAL", train.id, actual_time_s=train.arrived)
      # 청량리 승강장은 정차(수인분당은 회차 포함)가 끝나면 비운다. 통과 열차는 후미가 경로 끝을 지나면 비운다.
      if train.arrived is not None and (train.tail >= path.end_x if path.through else
                                        self.t + c.dt_s >= train.dwell_until - EPS):
        train.state = "DONE"
        train.cleared = self.t + c.dt_s
        self.note("CLEAR", train.id)
    self.t += c.dt_s
    self.step_count += 1
    self.resources()
    self.audit_count += len(active)

  def stop_point(self, train):
    # 다음 정지 위치: 남은 중간역, 청량리(통과 열차 제외) 순서다.
    path = self.paths[train.id]
    if train.next_stop < len(path.stops):
      return path.stops[train.next_stop]
    return path.arrival_x if train.arrived is None and not path.through else math.inf

  def validate_motion(self, train, x, v):
    c = self.config
    spec = train.service.vehicle
    change = (v - train.v) / c.dt_s
    if x < train.x - EPS or v < -EPS or v * 3.6 > min(c.line_speed_kmh, spec.max_speed_kmh) + EPS:
      raise Unsafe(f"t={self.t:.3f}: speed/position bound {train.id}")
    if change > spec.acceleration_mps2 + EPS or change < -spec.braking_mps2 - EPS:
      raise Unsafe(f"t={self.t:.3f}: acceleration bound {train.id}")
    # 한 단계에 여러 구간 경계를 지나도 지나간 구간을 모두 포함한다.
    for key in self.span(train, train.x + EPS, x - EPS):
      if self.reserved.get(key) != train.id:
        raise Unsafe(f"t={self.t:.3f}: unreserved block entry {train.id}/{key}")
    # 정지 위치가 이동권한 안이면 그 위치에 서는지만 본다(proposed_motion과 같은 기준).
    station = self.stop_point(train)
    if station <= train.authority + EPS:
      reach, limit = x + v * v / (2 * spec.braking_mps2), station
    else:
      reach, limit = x + v * v / (2 * spec.braking_mps2) + v * c.reaction_s, train.authority
    if reach > limit + EPS:
      raise Unsafe(f"t={self.t:.3f}: braking envelope {train.id}")

  def done(self):
    return all(t.state == "DONE" for t in self.trains.values())


def position(train):
  # 용산 기준 앞머리 위치다. 진입 역이 다른 열차끼리 비교할 때 쓴다.
  return train.x + train.base
