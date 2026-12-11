import csv
import json
import math
from dataclasses import dataclass, replace
from .config import Vehicle


ALIASES = {"경의중앙": "GYEONGUI", "경의중앙선": "GYEONGUI",
           "수인분당": "SUIN", "수인분당선": "SUIN", "KTX-이음": "KTX",
           "ITX-청춘": "ITX"}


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
  id: str
  kind: str
  departure: float
  arrival: float
  stops_wangsimni: bool
  lane: str
  vehicle: Vehicle
  weight: float = 1.0
  pass_speed_kmh: float = 80.0
  departure_delay_s: float = 0.0


def service_order(service):
  return service.departure, service.id


def load_timetable(path, vehicles, config):
  with open(path, encoding="utf-8-sig", newline="") as stream:
    reader = csv.DictReader(stream)
    required = {"train_id", "train_type", "scheduled_departure", "scheduled_arrival", "stops_wangsimni"}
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
        default_weight = {"KTX": config.ktx_weight, "ITX": config.itx_weight}.get(kind, config.commuter_weight)
        weight = float(row.get("weight") or default_weight)
        delay = float(row.get("departure_delay_s") or 0)
        speed = float(row.get("pass_speed_kmh") or config.base_speed_kmh)
        if any(not math.isfinite(v) for v in (weight, delay, speed, vehicle.length_m)):
          raise ValueError("Non-finite value")
        if weight <= 0 or delay < 0 or vehicle.length_m <= 0 or not 0 < speed <= min(config.line_speed_kmh, vehicle.max_speed_kmh):
          raise ValueError("Invalid weight, delay, length or pass speed")
        services.append(Service(ident, kind, departure, arrival, boolean(row["stops_wangsimni"]),
                                row.get("approach_track", "").strip() or ("suin" if kind == "SUIN" else "main"),
                                vehicle, weight, speed, delay))
        seen.add(ident)
      except (ValueError, TypeError) as exc:
        raise ValueError(f"CSV row {line}: {exc}") from exc
  if not services:
    raise ValueError("Timetable is empty")
  return sorted(services, key=service_order)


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
