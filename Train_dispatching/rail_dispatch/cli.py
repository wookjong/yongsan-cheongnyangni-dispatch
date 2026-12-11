import argparse
import csv
import json
import random
import time
from dataclasses import replace
from pathlib import Path
from .config import load_config
from .io import load_timetable, load_incidents
from .physics import World, Unsafe
from .search import Scheduler
from .output import Terminal, Recorder, json_write, summary


def run(services, config, incidents, output, policy="beam", display="auto", speed=0):
  terminal = Terminal(display)
  scheduler = Scheduler(config, policy, terminal.progress)
  world = World(services, config, incidents)
  recorder = Recorder(output)
  next_snapshot = world.t
  previous_events = []
  wall_start = time.perf_counter()
  try:
    while not world.done():
      if world.t - world.start > config.max_simulation_s:
        raise Unsafe("Simulation timeout: inspect blocked approach, timetable and exit resources")
      tick_start = time.perf_counter()
      world.prepare()
      current_events = list(world.events)
      world.events.extend(previous_events)
      reasons = scheduler.reasons(world)
      world.events = current_events
      if reasons:
        record = scheduler.search(world, reasons)
        recorder.search(record)
      recorder.events(world.events)
      world.events = []
      world.advance()
      previous_events = list(world.events)
      recorder.events(world.events)
      if world.t >= next_snapshot:
        recorder.snapshot(world)
        terminal.show(world, scheduler)
        next_snapshot = world.t + config.snapshot_s
      if speed > 0:
        pause = config.dt_s / speed - (time.perf_counter() - tick_start)
        if pause > 0:
          time.sleep(pause)
    totals = recorder.finish(world, scheduler)
    totals["wall_s"] = time.perf_counter() - wall_start
    json_write(Path(output) / "summary.json", totals)
    return world, scheduler, totals
  except (Unsafe, KeyboardInterrupt) as exc:
    json_write(Path(output) / "failure.json", {"time_s": world.t, "error": str(exc),
               "trains": {i: {"position_m": t.x, "speed_kmh": t.v * 3.6, "state": t.state,
                               "authority_m": t.authority} for i, t in world.trains.items()}})
    raise
  finally:
    recorder.close()


def comparison(services, config, incidents, output, display="quiet"):
  root = Path(output)
  normal_services = [replace(s, departure_delay_s=0) for s in services]
  direct = {i["train_id"] for i in incidents} | {s.id for s in services if s.departure_delay_s > 0}
  results, rows = {}, []
  for policy in ("fcfs", "beam"):
    for name, selected, events in (("normal", normal_services, []), ("disrupted", services, incidents)):
      print(f"RUN {policy}/{name}", flush=True)
      world, scheduler, totals = run(selected, config, events, root / f"{policy}_{name}", policy, display)
      results[(policy, name)] = (world, totals)
    normal, _ = results[(policy, "normal")]
    disrupted, totals = results[(policy, "disrupted")]
    propagated = 0.0
    for ident, train in disrupted.trains.items():
      delta = train.arrived - normal.trains[ident].arrived
      if ident not in direct:
        propagated += max(0, delta)
      rows.append({"policy": policy, "train_id": ident, "directly_affected": ident in direct,
                   "normal_arrival_s": normal.trains[ident].arrived, "disrupted_arrival_s": train.arrived,
                   "arrival_difference_s": delta,
                   "propagated_to_other_train_s": max(0, delta) if ident not in direct else 0})
    totals["propagated_arrival_delay_other_trains_s"] = propagated
  with (root / "comparison.csv").open("w", encoding="utf-8-sig", newline="") as stream:
    writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
  report = {f"{policy}_{name}": value[1] for (policy, name), value in results.items()}
  baseline = report["fcfs_disrupted"]["weighted_time_deviation"]
  optimized = report["beam_disrupted"]["weighted_time_deviation"]
  report["beam_improvement_over_fcfs_percent"] = None if baseline == 0 else 100 * (baseline - optimized) / baseline
  json_write(root / "comparison.json", report)
  return report


def parser():
  result = argparse.ArgumentParser(description="왕십리-청량리 이벤트 기반 Beam Search 배차 시뮬레이터")
  result.add_argument("command", choices=("run", "compare", "random-scenario"), nargs="?", default="run")
  result.add_argument("--timetable", default="examples/timetable.csv")
  result.add_argument("--config", default=None)
  result.add_argument("--scenario", default=None)
  result.add_argument("--out", default="runs/demo")
  result.add_argument("--policy", choices=("beam", "fcfs"), default="beam")
  result.add_argument("--display", choices=("auto", "live", "log", "quiet"), default="auto")
  result.add_argument("--speed", type=float, default=0, help="simulation seconds / real second; 0=fastest")
  result.add_argument("--seed", type=int, default=42)
  result.add_argument("--count", type=int, default=3)
  return result


def main():
  args = parser().parse_args()
  try:
    config, vehicles = load_config(args.config)
    services = load_timetable(args.timetable, vehicles, config)
    if args.speed < 0 or args.speed != args.speed or args.speed == float("inf"):
      raise ValueError("speed must be finite and nonnegative")
    incidents = load_incidents(args.scenario, services, config)
    if args.command == "random-scenario":
      if not 1 <= args.count <= len(services):
        raise ValueError("count must be between 1 and timetable size")
      rng = random.Random(args.seed)
      events = []
      for service in rng.sample(services, args.count):
        kind = rng.choice(["departure", "stop", "slow"])
        event = {"train_id": service.id, "kind": kind, "duration_s": rng.choice([60, 120, 180, 300])}
        if kind != "departure":
          event["at_position_m"] = round(rng.uniform(0.15, 0.6) * config.route_length_m)
        if kind == "slow":
          event["speed_kmh"] = 30
        events.append(event)
      Path(args.out).mkdir(parents=True, exist_ok=True)
      json_write(Path(args.out) / "scenario.json", events)
      print(f"Scenario: {Path(args.out) / 'scenario.json'}; seed={args.seed}")
    elif args.command == "compare":
      result = comparison(services, config, incidents, args.out, args.display)
      print(json.dumps(result, ensure_ascii=False, indent=2))
    else:
      _, _, totals = run(services, config, incidents, args.out, args.policy, args.display, args.speed)
      print(json.dumps(totals, ensure_ascii=False, indent=2))
  except (ValueError, OSError, Unsafe) as exc:
    raise SystemExit(f"ERROR: {exc}") from exc


if __name__ == "__main__":
  main()
