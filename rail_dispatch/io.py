import csv
import json
import math
from dataclasses import dataclass, replace
from .config import Vehicle
from .track import TRACK_FILE, load_track


ALIASES = {"경의중앙": "GYEONGUI", "경의중앙선": "GYEONGUI",
           "수인분당": "SUIN", "수인분당선": "SUIN", "KTX-이음": "KTX",
           "ITX-청춘": "ITX", "ITX회송": "ITX_DEAD", "화물": "FREIGHT"}


def seconds(value):
  parts = str(value).strip().split(":")
  if len(parts) == 1:
    result = float(parts[0])
  elif len(parts) in (2, 3):
    hour, minute = int(parts[0]), int(parts[1])
    second = float(parts[2]) if len(parts) == 3 else 0
    if hour < 0 or not 0 <= minute < 60 or not 0 <= second < 60:
      raise ValueError(f"Invalid time: {value}")
    result = hour * 3600 + minute * 60 + second
  else:
    raise ValueError(f"Invalid time: {value}")
  if not math.isfinite(result) or result < 0:
    raise ValueError(f"Invalid time: {value}")
  return result


def clock(value):
  if value is None:
    return "-"
  value = max(0, int(round(value)))
  return f"{value // 3600:02d}:{value // 60 % 60:02d}:{value % 60:02d}"


def boolean(value):
  value = str(value).strip().lower()
  if value in ("1", "true", "yes", "정차"):
    return True
  if value in ("0", "false", "no", "통과"):
    return False
  raise ValueError(f"Expected 0/1 or true/false, got {value!r}")


@dataclass(frozen=True)
class Service:
  """열차 한 편이다. departure는 진입점(용산, 수인분당은 왕십리) 출발·통과, arrival은 청량리 도착 예정시각이다.

  None인 경로 값(origin, approach, stops, dwell_s, terminal_dwell_s)은 World가 track.json 종류별 기본값으로 채운다.
  """
  id: str
  kind: str
  departure: float
  arrival: float
  vehicle: Vehicle
  weight: float = 1.0
  pass_speed_kmh: float = 45.0  # 접근 선로를 달려 진입점을 지나는 속도
  departure_delay_s: float = 0.0
  origin: str | None = None  # 출발 선로(YS-GJ-DN, YS-TERM, YS-KTX, WS-BD-3)
  approach: str | None = None  # 외부 접근 선로(seoul 등)
  stops: tuple | None = None  # 중간 정차역 코드
  loop: bool = False  # 서빙고 하행 대피선 사용
  loop_wait_s: float = 0.0  # 대피선에서 정차시간에 더해 기다리는 시간(뒤 열차 통과 대기, 시간표 값)
  yield_to: tuple = ()  # 대피선에서 먼저 보내는 열차 id. 이 열차들이 서빙고를 지나야 출발한다
  times: tuple = ()  # 역별 시간표 시각 ((역 코드, 초), ...). 정차역은 예정 출발, 통과역은 통과 시각
  platform: str | None = None  # 청량리 도착 승강장(없으면 종류별 배정)
  dwell_s: float | None = None
  terminal_dwell_s: float | None = None
  ws_wait_s: float | None = None  # 왕십리 대피선 추가 대기(None이면 본선, 운행 중 추월로만 정한다)
  ws_yield_to: tuple = ()  # 왕십리 대피선에서 먼저 보내는 열차 id(FCFS 규칙 추월)

  @property
  def lane(self):
    # 같은 선로에서 출발하는 열차끼리는 순서를 바꿀 수 없다.
    return self.approach or self.origin


def service_order(service):
  return service.departure, service.id


def load_timetable(path, vehicles, config):
  with open(path, encoding="utf-8-sig", newline="") as stream:
    reader = csv.DictReader(stream)
    required = {"train_id", "train_type", "scheduled_departure", "scheduled_arrival"}
    track = load_track(config.track_file or TRACK_FILE)
    if not required.issubset(reader.fieldnames or []):
      raise ValueError(f"Missing CSV columns: {sorted(required - set(reader.fieldnames or []))}")
    services, seen = [], set()
    for line, row in enumerate(reader, 2):
      try:
        ident = row["train_id"].strip()
        kind = ALIASES.get(row["train_type"].strip(), row["train_type"].strip().upper())
        if not ident or ident in seen or kind not in vehicles:
          raise ValueError("Empty/duplicate train ID or unknown train type")
        vehicle = vehicles[kind]
        if row.get("length_m"):
          vehicle = replace(vehicle, length_m=float(row["length_m"]))
        departure, arrival = seconds(row["scheduled_departure"]), seconds(row["scheduled_arrival"])
        if arrival <= departure:
          raise ValueError("Arrival must follow departure; use 24:xx after midnight")
        weights = {"KTX": config.ktx_weight, "ITX": config.itx_weight, "FREIGHT": config.freight_weight}
        default_weight = weights.get(kind, config.commuter_weight)
        weight = float(row.get("weight") or default_weight)
        delay = float(row.get("departure_delay_s") or 0)
        speed = float(row.get("pass_speed_kmh") or config.base_speed_kmh)
        if any(not math.isfinite(v) for v in (weight, delay, speed, vehicle.length_m)):
          raise ValueError("Non-finite value")
        top = min(config.line_speed_kmh, vehicle.max_speed_kmh)
        if weight <= 0 or delay < 0 or vehicle.length_m <= 0 or not 0 < speed <= top:
          raise ValueError("Invalid weight, delay, length or pass speed")
        route = route_columns(row, track)
        if any(not departure < at < arrival for _, at in route.get("times", ())):
          raise ValueError("Station times must lie between departure and arrival")
        services.append(Service(ident, kind, departure, arrival, vehicle, weight, speed, delay, **route))
        seen.add(ident)
      except (ValueError, TypeError) as exc:
        raise ValueError(f"CSV row {line}: {exc}") from exc
  if not services:
    raise ValueError("Timetable is empty")
  return sorted(services, key=service_order)


def route_columns(row, track):
  # 경로 열(origin, approach, stops, sb_loop, platform)이다. 비어 있으면 종류별 기본값을 쓴다.
  values = {}
  for name in ("origin", "approach", "platform"):
    if (row.get(name) or "").strip():
      values[name] = row[name].strip()
  if row.get("stops") is not None and row["stops"].strip():
    values["stops"] = tuple(c for c in row["stops"].replace("-", " ").split())
  values["loop"] = boolean(row.get("sb_loop") or 0)
  values["loop_wait_s"] = float(row.get("sb_wait_s") or 0)
  values["yield_to"] = tuple((row.get("sb_yield") or "").split())
  wait = values["loop_wait_s"]
  if not math.isfinite(wait) or wait < 0 or ((wait or values["yield_to"]) and not values["loop"]):
    raise ValueError("sb_wait_s and sb_yield must be >= 0 and need sb_loop=1")
  origins = set(track["origins"]) | {m["branch"] for m in track["merges"].values()}
  origin, approach = values.get("origin", next(iter(origins))), values.get("approach", "seoul")
  if origin not in origins or approach not in track["approaches"]:
    raise ValueError("Unknown origin or approach")
  if values.get("platform", "CR-3") not in {**track["terminal"]["platforms"], **track["turnbacks"]}:
    raise ValueError("Unknown platform")
  if any(c not in track["stations"] for c in values.get("stops", ())):
    raise ValueError("Unknown stop station")
  if (row.get("times") or "").strip():
    pairs = [item.split("=") for item in row["times"].split()]
    if any(len(p) != 2 or p[0] not in track["stations"] for p in pairs):
      raise ValueError("times must look like IC=07:03:00 OS=07:10:30")
    values["times"] = tuple((code, seconds(at)) for code, at in pairs)
  return values


def load_incidents(path, services, config):
  if not path:
    return []
  with open(path, encoding="utf-8-sig") as stream:
    items = json.load(stream)
  ids = {s.id for s in services}
  if not isinstance(items, list):
    raise ValueError("Scenario JSON must be a list")
  for i, item in enumerate(items):
    item["event_id"] = i
    if item.get("train_id") not in ids or item.get("kind") not in ("departure", "stop", "slow"):
      raise ValueError(f"Invalid scenario event {i}")
    duration = float(item.get("duration_s", 0))
    if not math.isfinite(duration) or duration <= 0:
      raise ValueError("duration_s must be positive")
    item["duration_s"] = duration
    if item["kind"] != "departure":
      if ("at_time" in item) == ("at_position_m" in item):
        raise ValueError("Use exactly one of at_time, at_position_m")
      if "at_time" in item:
        item["at_time"] = seconds(item["at_time"])
      else:
        pos = float(item["at_position_m"])
        if not math.isfinite(pos) or not 0 <= pos < config.route_length_m:
          raise ValueError("Incident position must be inside the route")
        item["at_position_m"] = pos
    if item["kind"] == "slow":
      cap = float(item.get("speed_kmh", 0))
      if not math.isfinite(cap) or not 0 < cap <= config.line_speed_kmh:
        raise ValueError("Invalid slow-event speed")
      item["speed_kmh"] = cap
  return items
