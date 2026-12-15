import csv
import json
import os
import sys
from pathlib import Path
from .io import clock
from .config import effective_weight


class Terminal:
  def __init__(self, mode="auto"):
    self.mode = "live" if mode == "auto" and sys.stdout.isatty() else ("log" if mode == "auto" else mode)
    if self.mode == "live" and os.name == "nt":
      # Windows 터미널에서 화면 지우기 같은 제어 문자를 쓰도록 켠다(외부 패키지 없이).
      import ctypes
      kernel = ctypes.windll.kernel32
      handle = kernel.GetStdHandle(-11)
      current = ctypes.c_ulong()
      if kernel.GetConsoleMode(handle, ctypes.byref(current)):
        kernel.SetConsoleMode(handle, current.value | 0x0004)

  def progress(self, item):
    if self.mode == "quiet":
      return
    message = (f"SEARCH {clock(item['time_s'])} | {item['stage']} | "
               f"evaluated={item['evaluations']} rejected={item['rejected']}")
    print(message, flush=True)

  def show(self, world, scheduler):
    if self.mode == "quiet":
      return
    if self.mode == "live":
      print("\033[2J\033[H", end="")
    counts = {}
    for train in world.trains.values():
      counts[train.state] = counts.get(train.state, 0) + 1
    print(f"YONGSAN > CHEONGNYANGNI | {clock(world.t)} | {scheduler.policy.upper()}")
    print(f"state={counts} | searches={scheduler.search_count} | rollouts={scheduler.evaluations}"
          f" | rejected={scheduler.rejected}")
    # 점유 중인 선로만 보여준다(전체 폐색은 60개가 넘는다).
    print("OCCUPIED " + " ".join(f"{key}={owner}" for key, owner in sorted(world.occupied.items())))
    print("TRAIN        TYPE      STATE       POS(m)  SPEED  TARGET   PLAN      ENTRY     ARRIVAL   AUTH(m)")
    visible = world.active()
    pending = [world.trains[i] for i in world.unfinished() if world.trains[i].state == "PENDING"][:4]
    for train in visible + pending:
      print(f"{train.id:<12} {train.service.kind:<9} {train.state:<10} {train.x:>7.1f} "
            f"{train.v * 3.6:>6.1f} {train.target_kmh:>7.1f} {clock(world.gates[train.id]):>9} "
            f"{clock(train.entered):>9} {clock(train.arrived):>9} {train.authority:>8.0f}")
    if scheduler.history:
      last = scheduler.history[-1]
      print(f"LAST SEARCH | cost={last['cost']:.2f} | {last['evaluations']} rollouts | {last['wall_s']:.3f}s"
            f" | {','.join(last['reasons'])}")
    print("Legend: train ID=occupied, :ID=reserved, .=free", flush=True)


def json_write(path, data):
  Path(path).write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")


def station_deviation(world, train):
  # 시간표 역(times)마다 |실제 출발·통과시각 - 예정시각|의 합이다. 시각이 없으면 0이다.
  return sum(abs(actual - at) for actual, (_, at, _) in zip(train.passed, world.paths[train.id].timed))


def summary(world, scheduler):
  rows = []
  for train in world.trains.values():
    s = train.service
    lateness = 0.0 if train.arrived is None else train.arrived - s.arrival
    weighted_priority = effective_weight(s.weight, lateness, world.config.quadratic_weight_scale_s)
    rows.append({"train_id": train.id, "train_type": s.kind, "weight": s.weight,
                 "effective_weight": weighted_priority,
                 "scheduled_departure": clock(s.departure), "scheduled_arrival": clock(s.arrival),
                 "actual_departure": clock(train.entered), "actual_arrival": clock(train.arrived),
                 "scheduled_departure_s": s.departure, "scheduled_arrival_s": s.arrival,
                 "actual_departure_s": train.entered, "actual_arrival_s": train.arrived,
                 "departure_deviation_s": None if train.entered is None else train.entered - s.departure,
                 "arrival_deviation_s": None if train.arrived is None else train.arrived - s.arrival,
                 "station_deviation_s": station_deviation(world, train),
                 "stopped_time_s": train.wait_s, "clearance_s": train.cleared, "state": train.state})
  weighted, unweighted, delay = 0.0, 0.0, 0.0
  for row in rows:
    if row["departure_deviation_s"] is not None and row["arrival_deviation_s"] is not None:
      dep, arr = row["departure_deviation_s"], row["arrival_deviation_s"]
      unweighted += abs(dep) + abs(arr) + row["station_deviation_s"]
      weight = effective_weight(row["weight"], arr, world.config.quadratic_weight_scale_s)
      weighted += weight * (world.config.entry_weight * abs(dep) + world.config.arrival_weight * abs(arr)
                            + world.config.station_weight * row["station_deviation_s"])
      delay += max(0, arr)
  missed = [i["event_id"] for i in world.incidents if i["event_id"] not in world.triggered]
  return rows, {"policy": scheduler.policy, "train_count": len(rows),
                "completed": sum(t.state == "DONE" for t in world.trains.values()),
                "weighted_time_deviation": weighted, "unweighted_time_deviation_s": unweighted,
                "total_arrival_lateness_s": delay, "searches": scheduler.search_count,
                "rollouts": scheduler.evaluations, "rejected_rollouts": scheduler.rejected,
                "search_wall_s": sum(h["wall_s"] for h in scheduler.history),
                "deviations": {kind: sum(d["kind"] == kind for d in scheduler.deviations)
                               for kind in ("order", "hold", "speed", "overtake")},
                "simulation_steps": world.step_count, "safety_checks": world.audit_count,
                "safety_violations": 0, "untriggered_incidents": missed,
                "entry_order": world.entry_sequence}


class Recorder:
  def __init__(self, directory):
    self.path = Path(directory)
    self.path.mkdir(parents=True, exist_ok=True)
    self.trajectory_file = (self.path / "trajectory.csv").open("w", newline="", encoding="utf-8-sig")
    self.writer = csv.writer(self.trajectory_file)
    self.writer.writerow(["time_s", "train_id", "state", "position_m", "speed_kmh",
                          "acceleration_mps2", "authority_m", "target_kmh"])
    self.events_file = (self.path / "events.jsonl").open("w", encoding="utf-8")
    self.search_file = (self.path / "search.jsonl").open("w", encoding="utf-8")

  def snapshot(self, world):
    for train in world.active():
      self.writer.writerow([round(world.t, 3), train.id, train.state, round(train.x, 4),
                            round(train.v * 3.6, 4), round(train.acceleration, 5),
                            round(train.authority, 3), round(train.target_kmh, 3)])
    self.trajectory_file.flush()

  def events(self, events):
    for event in events:
      self.events_file.write(json.dumps(event, ensure_ascii=False, allow_nan=False) + "\n")
    self.events_file.flush()

  def search(self, record):
    self.search_file.write(json.dumps(record, ensure_ascii=False, allow_nan=False) + "\n")
    self.search_file.flush()

  def close(self):
    self.trajectory_file.close()
    self.events_file.close()
    self.search_file.close()

  def finish(self, world, scheduler):
    rows, totals = summary(world, scheduler)
    with (self.path / "results.csv").open("w", newline="", encoding="utf-8-sig") as stream:
      writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
      writer.writeheader()
      writer.writerows(rows)
    json_write(self.path / "summary.json", totals)
    json_write(self.path / "deviations.json", scheduler.deviations)
    json_write(self.path / "effective_config.json", vars(world.config))
    json_write(self.path / "effective_vehicles.json", {t.id: vars(t.service.vehicle) for t in world.trains.values()})
    return totals
