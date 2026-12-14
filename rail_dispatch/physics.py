"""Independent movement, fixed blocks, braking envelopes and safety checks.

Positions denote the front of a train; x=0 is Wangsimni, x=L Cheongnyangni.
Negative blocks are keyed by approach lane. Nonnegative blocks are shared.
"""
import copy
import math
from dataclasses import dataclass, field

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

  @property
  def id(self):
    return self.service.id

  @property
  def tail(self):
    return self.x - self.service.vehicle.length_m


def front_order(train):
  return -train.x, train.service.departure, train.id


def motion(v, target, dt, acceleration, braking):
  """Exact ramp to target followed by cruise within a single step."""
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
  def __init__(self, services, config, incidents=()):
    self.config = config
    extra = {}
    for item in incidents:
      if item["kind"] == "departure":
        extra[item["train_id"]] = extra.get(item["train_id"], 0) + item["duration_s"]
    self.trains = {}
    for service in services:
      ready = service.departure + service.departure_delay_s + extra.get(service.id, 0)
      lead = 0 if service.stops_wangsimni else config.approach_length_m / (service.pass_speed_kmh / 3.6)
      self.trains[service.id] = Train(service, ready, ready - lead)
    self.t = min(t.spawn_at for t in self.trains.values())
    self.start = self.t
    self.order = [s.id for s in services]
    self.gates = {s.id: self.trains[s.id].ready for s in services}
    self.planned = {}
    # 기본 속도 정책은 시간표 추종이다. 지연이 없으면 예정 시각에 맞춰 달리고, 늦으면 최고속도까지 올린다.
    self.modes = {s.id: "timetable" for s in services}
    self.token = None
    self.occupied = {}
    self.reserved = {}
    self.events = []
    self.incidents = [dict(i) for i in incidents if i["kind"] != "departure"]
    self.triggered = set()
    self.prediction = False
    self.entry_sequence = []
    self.step_count = 0
    self.audit_count = 0

  def clone(self):
    result = copy.copy(self)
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
    result.entry_sequence = list(self.entry_sequence)
    result.events = []
    result.prediction = True
    return result

  def note(self, kind, ident="", **details):
    if self.prediction:
      return
    self.events.append({"time_s": round(self.t, 3), "event": kind, "train_id": ident, **details})

  def active(self):
    return sorted((t for t in self.trains.values() if t.state not in ("PENDING", "DONE")), key=front_order)

  def unfinished(self):
    return [ident for ident in self.order if self.trains[ident].entered is None]

  def key(self, train, block):
    return (train.service.lane if block < 0 else "ROUTE", block)

  def body(self, train, x=None):
    if x is None:
      x = train.x
    size = self.config.block_length_m
    lo = math.floor((x - train.service.vehicle.length_m + EPS) / size)
    hi = math.floor((x - EPS) / size)
    return {self.key(train, k) for k in range(lo, hi + 1)}

  def resources(self):
    occupancy = {}
    for train in self.active():
      for key in self.body(train):
        if key in occupancy and occupancy[key] != train.id:
          raise Unsafe(f"t={self.t:.3f}: block collision {key}: {train.id}/{occupancy[key]}")
        occupancy[key] = train.id
    for key, owner in self.occupied.items():
      if occupancy.get(key) != owner:
        if self.reserved.get(key) == owner:
          self.reserved.pop(key)
        self.note("BLOCK_RELEASE", owner, block=key)
    self.occupied = occupancy
    self.reserved = {key: owner for key, owner in self.reserved.items()
                     if self.trains[owner].state != "DONE"}

  def free_for(self, key, ident):
    for table in (self.occupied, self.reserved):
      if key in table and table[key] != ident:
        return False
    return True

  def spawn(self):
    for ident in self.order:
      train = self.trains[ident]
      if train.state != "PENDING" or self.t + EPS < train.spawn_at:
        continue
      # Same approach lane cannot spawn out of timetable order.
      previous = self.order[:self.order.index(ident)]
      if any(self.trains[p].service.lane == train.service.lane and self.trains[p].state == "PENDING" for p in previous):
        continue
      x = 0.0 if train.service.stops_wangsimni else -self.config.approach_length_m
      v = 0.0 if train.service.stops_wangsimni else train.service.pass_speed_kmh / 3.6
      # A stopped service may materialize at its platform only after preceding
      # services on that lane have entered the shared line.
      if train.service.stops_wangsimni and any(self.trains[p].service.lane == train.service.lane and self.trains[p].entered is None for p in previous):
        continue
      b = train.service.vehicle.braking_mps2
      reach = x + stop_distance(v, b, self.config.reaction_s, self.config.safety_margin_m)
      last = math.floor(reach / self.config.block_length_m)
      first = math.floor((x - train.service.vehicle.length_m) / self.config.block_length_m)
      keys = [self.key(train, k) for k in range(first, last + 1)]
      if any(not self.free_for(k, ident) for k in keys):
        continue
      train.x, train.v, train.state = x, v, "APPROACH"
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
    self.resources()
    self.spawn()
    self.inject()

  def claim_merge(self):
    if self.token is not None:
      return
    pending = self.unfinished()
    if not pending:
      return
    train = self.trains[pending[0]]
    if train.state != "APPROACH":
      return
    travel = max(0, -train.x) / max(train.v, 1.0)
    gate = max(train.ready, self.gates.get(train.id, train.ready))
    if gate > self.t + travel + self.config.dt_s:
      return
    # Reserve enough shared track before committing a moving approach train.
    b = train.service.vehicle.braking_mps2
    reach = max(1.0, stop_distance(train.v, b, self.config.reaction_s, self.config.safety_margin_m))
    count = math.ceil(reach / self.config.block_length_m)
    if all(self.free_for(("ROUTE", k), train.id) for k in range(count)):
      self.token = train.id
      self.note("MERGE_COMMIT", train.id)

  def authority_for(self, train):
    c = self.config
    size = c.block_length_m
    top = min(c.line_speed_kmh, train.service.vehicle.max_speed_kmh) / 3.6
    horizon = stop_distance(top, train.service.vehicle.braking_mps2, c.reaction_s + c.dt_s, c.safety_margin_m) + size
    first = math.floor((train.x + EPS) / size)
    last = math.ceil((train.x + horizon) / size)
    endpoint = first * size
    train.blocking_train = None
    for block in range(first, last):
      if block >= 0 and train.entered is None and self.token != train.id:
        pending = self.unfinished()
        if pending and pending[0] != train.id:
          train.blocking_train = pending[0]
        else:
          train.blocking_train = self.occupied.get(("ROUTE", block)) or self.reserved.get(("ROUTE", block))
          if train.blocking_train == train.id:
            train.blocking_train = None
        break
      key = self.key(train, block)
      if not self.free_for(key, train.id):
        train.blocking_train = self.occupied.get(key) or self.reserved.get(key)
        break
      self.reserved[key] = train.id
      endpoint = (block + 1) * size
    train.authority = endpoint
    return endpoint

  def remaining_estimate(self, train, speed_kmh=None):
    c = self.config
    speed = (speed_kmh or c.base_speed_kmh) / 3.6
    distance = max(0, c.route_length_m - train.x)
    a, b = train.service.vehicle.acceleration_mps2, train.service.vehicle.braking_mps2
    cruise = distance / speed
    acceleration_loss = max(0, speed - train.v) ** 2 / (2 * a * speed)
    braking_loss = speed / (2 * b)
    return cruise + acceleration_loss + braking_loss + train.stop_remaining

  def minimum_time(self, train, speed_kmh=None):
    """최고속도(또는 speed_kmh)까지 가속 -> 순항 -> 청량리 정지 제동으로 남은 구간을 가장 빨리 달리는 시간이다.

    짧은 거리에서는 최고속도에 닿기 전에 제동하는 삼각형 속도 곡선을 쓴다. 남은 외부 정차시간을 더한다.
    """
    c = self.config
    cap = (speed_kmh or min(c.line_speed_kmh, train.service.vehicle.max_speed_kmh)) / 3.6
    d = max(0, c.route_length_m - train.x)
    v0, a, b = train.v, train.service.vehicle.acceleration_mps2, train.service.vehicle.braking_mps2
    if v0 * v0 / (2 * b) >= d:
      return (2 * d / v0 if v0 > 0 else 0.0) + train.stop_remaining
    peak = min(cap, math.sqrt((2 * a * b * d + b * v0 * v0) / (a + b)))
    if peak < v0:
      peak = v0
    accel = max(0, peak - v0) / a
    accel_d = max(0, peak * peak - v0 * v0) / (2 * a)
    brake_d = peak * peak / (2 * b)
    cruise = max(0, d - accel_d - brake_d) / peak
    return accel + cruise + peak / b + train.stop_remaining

  @staticmethod
  def cruise_speed(d, v0, left, a, b):
    """거리 d를 left초 안에 달리는 가장 낮은 순항속도(m/s)다. 불가능하면 inf를 반환한다.

    remaining_estimate(v) <= left 를 v에 대한 이차부등식으로 풀어 반복 계산 없이 구한다.
    """
    best = math.inf
    # 가속이 필요한 속도(v >= v0): d/v + (v-v0)^2/(2av) + v/(2b) <= left
    # 감속만 필요한 속도(v < v0): d/v + v/(2b) <= left
    for qa, qb, qc, lo, hi in ((1 / (2 * a) + 1 / (2 * b), -v0 / a - left, d + v0 * v0 / (2 * a), v0, math.inf),
                               (1 / (2 * b), -left, d, 0.0, v0)):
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
    # 시간표대로(왕십리 예정 출발 -> 청량리 예정 도착) 달릴 때의 순항속도(m/s)다. 열차마다 한 번 계산한다.
    if train.id not in self.planned:
      c, s = self.config, train.service
      v0 = 0.0 if s.stops_wangsimni else s.pass_speed_kmh / 3.6
      self.planned[train.id] = self.cruise_speed(c.route_length_m, v0, s.arrival - s.departure,
                                                 s.vehicle.acceleration_mps2, s.vehicle.braking_mps2)
    return self.planned[train.id]

  def recovery_limit(self, train):
    # 기본 정책(timetable)에서 늦은 열차가 낼 수 있는 최고 순항속도(km/h)다.
    c = self.config
    cap = min(c.line_speed_kmh, train.service.vehicle.max_speed_kmh)
    return min(cap, max(c.recovery_speed_kmh, self.planned_speed(train) * 3.6))

  def schedule_speed(self, train):
    """예정 도착시각(여유 schedule_margin_s 포함)을 지키는 가장 낮은 순항속도(km/h)를 구한다.

    늦어서 예정 시각을 지킬 수 없으면 회복 상한까지만 올린다. 회복 상한은 recovery_speed_kmh와
    그 열차가 시간표대로 달리는 속도 중 큰 값이다(실측: 이 구간에서는 지연을 거의 회복하지 않는다).
    시간표보다 앞서 있으면 schedule_min_speed_kmh 아래로는 늦추지 않는다.
    """
    c = self.config
    recovery = self.recovery_limit(train) / 3.6
    low = min(c.schedule_min_speed_kmh / 3.6, recovery)
    left = train.service.arrival - c.schedule_margin_s - self.t - train.stop_remaining
    d = max(0, c.route_length_m - train.x)
    best = self.cruise_speed(d, train.v, left, train.service.vehicle.acceleration_mps2, train.service.vehicle.braking_mps2)
    return max(low, min(best, recovery)) * 3.6

  def target_speed(self, train):
    c = self.config
    delay = max(0.0, self.t + self.remaining_estimate(train) - train.service.arrival)
    if train.entered is not None:
      delay = max(delay, train.entered - train.service.departure)
    cap = min(c.line_speed_kmh, train.service.vehicle.max_speed_kmh)
    recovery = min(cap, c.base_speed_kmh + (cap - c.base_speed_kmh) * min(1.0, delay / c.recovery_full_delay_s))
    mode = self.modes.get(train.id, "timetable")
    target = self.schedule_speed(train)
    if mode == "base":
      target = c.base_speed_kmh
    elif mode == "recover":
      target = recovery
    elif mode == "follow":
      leaders = [t for t in self.active() if t.id != train.id and t.x > train.x and
                 (t.x >= 0 and train.x >= 0 or t.service.lane == train.service.lane)]
      if leaders:
        leader = min(leaders, key=position)
        # Estimate clearance of the leader's rear block from current speed.
        boundary = (math.floor(leader.tail / c.block_length_m) + 1) * c.block_length_m
        release_s = (boundary - leader.tail) / max(leader.v, 1)
        gap = max(0, train.authority - train.x - c.safety_margin_m)
        target = min(recovery, max(10, gap / max(release_s, 1) * 3.6), max(10, leader.v * 3.6))
    if train.entered is None:
      gate = max(train.ready, self.gates.get(train.id, train.ready))
      if gate > self.t and train.x < -EPS:
        target = min(target, max(0, -train.x / (gate - self.t) * 3.6))
      if train.x >= -EPS and gate > self.t + EPS:
        target = 0
    if train.arrived is not None:
      target = c.exit_speed_kmh
      if self.t < train.dwell_until - EPS:
        target = 0
    train.slow_events = [(end, cap) for end, cap in train.slow_events if end > self.t]
    for _, slow_cap in train.slow_events:
      target = min(target, slow_cap)
    if train.stop_remaining > EPS:
      target = 0
    return max(0, min(target, cap))

  def proposed_motion(self, train, authority, target):
    c = self.config
    a, b = train.service.vehicle.acceleration_mps2, train.service.vehicle.braking_mps2
    margin = min(c.safety_margin_m, max(0, authority - train.x))
    station = c.route_length_m if train.arrived is None else math.inf
    gate = max(train.ready, self.gates.get(train.id, train.ready))
    gate_closed = train.entered is None and self.t + c.dt_s < gate - EPS
    dt, x0, v0, reaction = c.dt_s, train.x, train.v, c.reaction_s

    def admissible(value):
      dx, v = motion(v0, value, dt, a, b)
      x = x0 + dx
      envelope = x + v * reaction + v * v / (2 * b) + margin
      early = gate_closed and x > EPS
      return envelope <= authority + EPS and x + v * v / (2 * b) <= station + EPS and not early

    # Immediate pruning: even maximum service braking cannot preserve authority.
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

  def advance(self):
    c = self.config
    self.reserved = dict(self.occupied)
    self.claim_merge()
    active = self.active()
    proposals = {}
    constraints = {}
    for train in active:
      authority = self.authority_for(train)
      target = self.target_speed(train)
      train.target_kmh = target
      new_x, new_v = self.proposed_motion(train, authority, target)
      proposals[train.id] = (new_x, new_v)
      if not self.prediction and train.blocking_train is not None and train.arrived is None:
        free_x, _ = self.proposed_motion(train, math.inf, target)
        constraints[train.id] = free_x - new_x > 0.02
      self.validate_motion(train, new_x, new_v)
    # Independent simultaneous-body and no-overtake check before committing.
    bodies = {}
    for train in active:
      x, v = proposals[train.id]
      for key in self.body(train, x):
        if key in bodies and bodies[key] != train.id:
          raise Unsafe(f"t={self.t:.3f}: predicted block collision {key}")
        bodies[key] = train.id
    entered = [self.trains[i] for i in self.entry_sequence if self.trains[i].state != "DONE"]
    for leader, follower in zip(entered, entered[1:]):
      if proposals[follower.id][0] > proposals[leader.id][0] - leader.service.vehicle.length_m + EPS:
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
      if train.entered is None and x > EPS:
        if self.token != train.id:
          raise Unsafe(f"Uncommitted merge: {train.id}")
        # Entry timestamp is interpolated within the integration step.
        fraction = 0 if previous_x >= -EPS else min(1, -previous_x / max(x - previous_x, EPS))
        train.entered = self.t + c.dt_s * fraction
        if train.entered + 0.01 < max(train.ready, self.gates[train.id]):
          raise Unsafe(f"Early entry: {train.id}")
        train.state = "RUNNING"
        self.entry_sequence.append(train.id)
        self.token = None
        self.note("ENTRY", train.id, actual_time_s=train.entered)
      if train.arrived is None and x >= c.route_length_m - 0.02 and v < 0.05:
        train.x, train.v = c.route_length_m, 0.0
        train.arrived = self.t + c.dt_s
        train.dwell_until = train.arrived + c.exit_dwell_s
        train.state = "DWELL"
        self.note("ARRIVAL", train.id, actual_time_s=train.arrived)
      if train.arrived is not None and self.t >= train.dwell_until:
        train.state = "EXIT"
      if train.tail >= c.route_length_m + c.block_length_m:
        train.state = "DONE"
        train.cleared = self.t + c.dt_s
        self.note("CLEAR", train.id)
    self.t += c.dt_s
    self.step_count += 1
    self.resources()
    self.audit_count += len(active)

  def validate_motion(self, train, x, v):
    c = self.config
    spec = train.service.vehicle
    change = (v - train.v) / c.dt_s
    if x < train.x - EPS or v < -EPS or v * 3.6 > min(c.line_speed_kmh, spec.max_speed_kmh) + EPS:
      raise Unsafe(f"t={self.t:.3f}: speed/position bound {train.id}")
    if change > spec.acceleration_mps2 + EPS or change < -spec.braking_mps2 - EPS:
      raise Unsafe(f"t={self.t:.3f}: acceleration bound {train.id}")
    # Include all swept blocks, even if the step crosses more than one boundary.
    size = c.block_length_m
    for block in range(math.floor((train.x + EPS) / size), math.floor((x - EPS) / size) + 1):
      key = self.key(train, block)
      if self.reserved.get(key) != train.id:
        raise Unsafe(f"t={self.t:.3f}: unreserved block entry {train.id}/{key}")
    if x + v * v / (2 * spec.braking_mps2) + v * c.reaction_s > train.authority + EPS:
      raise Unsafe(f"t={self.t:.3f}: braking envelope {train.id}")

  def done(self):
    return all(t.state == "DONE" for t in self.trains.values())


def position(train):
  return train.x
