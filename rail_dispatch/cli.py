import argparse
import csv
import json
import math
import random
import time
from dataclasses import replace
from pathlib import Path
from .config import effective_weight, load_config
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
                               "authority_m": t.authority if math.isfinite(t.authority) else None}
                                for i, t in world.trains.items()}})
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


def random_events(services, config, seed, count):
  # 무작위 지연 시나리오: count개 열차를 골라 출발 지연·운행 중 정차·서행 중 하나를 넣는다.
  # 같은 seed는 같은 시나리오를 만든다.
  if not 1 <= count <= len(services):
    raise ValueError("count must be between 1 and timetable size")
  rng = random.Random(seed)
  events = []
  paths = World(services, config).paths
  for service in rng.sample(services, count):
    kind = rng.choice(["departure", "stop", "slow"])
    event = {"train_id": service.id, "kind": kind, "duration_s": rng.choice([60, 120, 180, 300])}
    if kind != "departure":
      event["at_position_m"] = round(rng.uniform(0.15, 0.6) * paths[service.id].arrival_x)
    if kind == "slow":
      event["speed_kmh"] = 30
    events.append(event)
  return events


def random_comparison(services, config, seeds, count, output, display="quiet"):
  # 무작위 지연 테스트 케이스: seed마다 시나리오를 만들어 FCFS·Beam 비교를 반복하고 표로 모은다.
  root = Path(output)
  rows = []
  for seed in seeds:
    folder = root / f"seed_{seed}"
    folder.mkdir(parents=True, exist_ok=True)
    json_write(folder / "scenario.json", random_events(services, config, seed, count))
    incidents = load_incidents(folder / "scenario.json", services, config)
    print(f"SEED {seed}", flush=True)
    report = comparison(services, config, incidents, folder, display)
    fcfs, beam = report["fcfs_disrupted"], report["beam_disrupted"]
    rows.append({"seed": seed, "events": count,
                 "fcfs_weighted_time_deviation": fcfs["weighted_time_deviation"],
                 "beam_weighted_time_deviation": beam["weighted_time_deviation"],
                 "fcfs_arrival_lateness_s": fcfs["total_arrival_lateness_s"],
                 "beam_arrival_lateness_s": beam["total_arrival_lateness_s"],
                 "beam_improvement_over_fcfs_percent": report["beam_improvement_over_fcfs_percent"],
                 "beam_deviations": sum(beam["deviations"].values())})
  with (root / "random_comparison.csv").open("w", encoding="utf-8-sig", newline="") as stream:
    writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
  gains = [r["beam_improvement_over_fcfs_percent"] for r in rows if r["beam_improvement_over_fcfs_percent"] is not None]
  result = {"seeds": list(seeds), "events_per_seed": count,
            "fcfs_weighted_time_deviation_mean": sum(r["fcfs_weighted_time_deviation"] for r in rows) / len(rows),
            "beam_weighted_time_deviation_mean": sum(r["beam_weighted_time_deviation"] for r in rows) / len(rows),
            "beam_improvement_percent_mean": sum(gains) / len(gains) if gains else None,
            "beam_improvement_percent_min": min(gains) if gains else None,
            "beam_improvement_percent_max": max(gains) if gains else None,
            "beam_worse_than_fcfs_seeds": [r["seed"] for r in rows if r["beam_weighted_time_deviation"] > r["fcfs_weighted_time_deviation"] + 1e-6]}
  json_write(root / "random_comparison.json", result)
  return result


def random_departure_services(services, config, seed):
  # Every train receives a reproducible nonnegative Gaussian departure delay.
  rng = random.Random(seed)
  sampled = []
  for service in services:
    if config.random_departure_std_s == 0:
      delay = min(config.random_departure_max_s, config.random_departure_mean_s)
    else:
      while True:
        delay = rng.gauss(config.random_departure_mean_s, config.random_departure_std_s)
        if 0 <= delay <= config.random_departure_max_s:
          break
    sampled.append(replace(service, departure_delay_s=delay, loop=False, ws_wait_s=None,
                           loop_wait_s=0.0, yield_to=()))
  return sampled


def random_departure_comparison(services, config, seeds, output, display="quiet"):
  # Paired seeds compare the same sampled delays with the passing sidings enabled and disabled.
  if not seeds:
    raise ValueError("seeds must not be empty")
  root = Path(output)
  root.mkdir(parents=True, exist_ok=True)
  rows = []
  for seed in seeds:
    print(f"SEED {seed}", flush=True)
    folder = root / f"seed_{seed}"
    folder.mkdir(parents=True, exist_ok=True)
    normal = [replace(s, departure_delay_s=0, loop=False, ws_wait_s=None, loop_wait_s=0.0, yield_to=())
              for s in services]
    delayed = random_departure_services(services, config, seed)
    json_write(folder / "departure_delays.json",
               [{"train_id": s.id, "delay_s": s.departure_delay_s} for s in delayed])
    baseline_world, _, _ = run(normal, replace(config, allow_overtake=False), [], folder / "normal",
                               "fcfs", display)
    runs = {}
    propagation = {}
    for label, allow_overtake in (("without_overtaking", False), ("with_overtaking", True)):
      world, _, totals = run(delayed, replace(config, allow_overtake=allow_overtake), [],
                             folder / label, "beam", display)
      weighted_beyond_input, beyond_input = 0.0, 0.0
      for ident, train in world.trains.items():
        delta = train.arrived - baseline_world.trains[ident].arrived
        excess = max(0.0, delta - train.service.departure_delay_s)
        beyond_input += excess
        weight = effective_weight(train.service.weight, train.arrived - train.service.arrival,
                                  config.quadratic_weight_scale_s)
        weighted_beyond_input += weight * excess
      runs[label] = totals
      propagation[label] = {"arrival_delay_beyond_departure_input_s": beyond_input,
                            "weighted_arrival_delay_beyond_departure_input": weighted_beyond_input}
    no_overtake = runs["without_overtaking"]
    overtaking = runs["with_overtaking"]
    chosen = "with_overtaking" if overtaking["weighted_time_deviation"] < no_overtake["weighted_time_deviation"] else "without_overtaking"
    rows.append({
      "seed": seed,
      "sampled_departure_delay_mean_s": sum(s.departure_delay_s for s in delayed) / len(delayed),
      "without_overtaking_weighted_deviation": no_overtake["weighted_time_deviation"],
      "with_overtaking_weighted_deviation": overtaking["weighted_time_deviation"],
      "weighted_deviation_improvement_percent": (
        None if no_overtake["weighted_time_deviation"] == 0 else
        100 * (no_overtake["weighted_time_deviation"] - overtaking["weighted_time_deviation"]) /
        no_overtake["weighted_time_deviation"]),
      "without_overtaking_total_arrival_lateness_s": no_overtake["total_arrival_lateness_s"],
      "with_overtaking_total_arrival_lateness_s": overtaking["total_arrival_lateness_s"],
      "overtake_decisions": overtaking["deviations"]["overtake"],
      "without_overtaking_delay_beyond_input_s": propagation["without_overtaking"]["arrival_delay_beyond_departure_input_s"],
      "with_overtaking_delay_beyond_input_s": propagation["with_overtaking"]["arrival_delay_beyond_departure_input_s"],
      "without_overtaking_weighted_delay_beyond_input": propagation["without_overtaking"]["weighted_arrival_delay_beyond_departure_input"],
      "with_overtaking_weighted_delay_beyond_input": propagation["with_overtaking"]["weighted_arrival_delay_beyond_departure_input"],
      "selected": chosen,
    })
    json_write(folder / "comparison.json", {"without_overtaking": no_overtake,
               "with_overtaking": overtaking, "propagation": propagation, "selected": chosen})
  with (root / "random_departure_comparison.csv").open("w", encoding="utf-8-sig", newline="") as stream:
    writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
  selected = [r["selected"] for r in rows]
  result = {
    "seeds": list(seeds),
    "trains_per_seed": len(services),
    "delay_distribution": {"family": "truncated_gaussian", "mean_s": config.random_departure_mean_s,
                           "std_s": config.random_departure_std_s,
                           "bounds_s": [0, config.random_departure_max_s]},
    "without_overtaking_weighted_deviation_mean": sum(r["without_overtaking_weighted_deviation"] for r in rows) / len(rows),
    "with_overtaking_weighted_deviation_mean": sum(r["with_overtaking_weighted_deviation"] for r in rows) / len(rows),
    "weighted_deviation_improvement_percent_mean": sum(r["weighted_deviation_improvement_percent"] or 0 for r in rows) / len(rows),
    "sampled_departure_delay_mean_s": sum(r["sampled_departure_delay_mean_s"] for r in rows) / len(rows),
    "without_overtaking_total_arrival_lateness_mean_s": sum(r["without_overtaking_total_arrival_lateness_s"] for r in rows) / len(rows),
    "with_overtaking_total_arrival_lateness_mean_s": sum(r["with_overtaking_total_arrival_lateness_s"] for r in rows) / len(rows),
    "overtake_decisions_mean": sum(r["overtake_decisions"] for r in rows) / len(rows),
    "without_overtaking_delay_beyond_input_mean_s": sum(r["without_overtaking_delay_beyond_input_s"] for r in rows) / len(rows),
    "with_overtaking_delay_beyond_input_mean_s": sum(r["with_overtaking_delay_beyond_input_s"] for r in rows) / len(rows),
    "without_overtaking_weighted_delay_beyond_input_mean": sum(r["without_overtaking_weighted_delay_beyond_input"] for r in rows) / len(rows),
    "with_overtaking_weighted_delay_beyond_input_mean": sum(r["with_overtaking_weighted_delay_beyond_input"] for r in rows) / len(rows),
    "overtaking_selected_seeds": sum(choice == "with_overtaking" for choice in selected),
    "without_overtaking_selected_seeds": sum(choice == "without_overtaking" for choice in selected),
  }
  json_write(root / "random_departure_comparison.json", result)
  return result


def parser():
  result = argparse.ArgumentParser(description="용산-청량리 이벤트 기반 Beam Search 배차 시뮬레이터")
  result.add_argument("command", choices=("run", "compare", "random-scenario", "random-compare",
                                          "random-departure-compare"), nargs="?", default="run")
  result.add_argument("--timetable", default="examples/timetable.csv")
  result.add_argument("--config", default=None)
  result.add_argument("--scenario", default=None)
  result.add_argument("--out", default="runs/demo")
  result.add_argument("--policy", choices=("beam", "fcfs"), default="beam")
  result.add_argument("--display", choices=("auto", "live", "log", "quiet"), default="auto")
  result.add_argument("--speed", type=float, default=0, help="simulation seconds / real second; 0=fastest")
  result.add_argument("--seed", type=int, default=42)
  result.add_argument("--count", type=int, default=3)
  result.add_argument("--overtake", choices=("on", "off"), default=None,
                      help="운행 중 서빙고 대피선 추월(FCFS는 규칙, Beam은 예측). 기본: 설정값(on)")
  result.add_argument("--workers", type=int, default=None, help="Beam 후보를 동시에 평가할 프로세스 수(기본: 설정값 4)")
  result.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3, 4, 5], help="random-compare에서 반복할 seed 목록")
  return result


def main():
  args = parser().parse_args()
  try:
    config, vehicles = load_config(args.config)
    if args.workers is not None:
      config = replace(config, workers=args.workers)
      config.validate()
    if args.overtake is not None:
      config = replace(config, allow_overtake=args.overtake == "on")
    services = load_timetable(args.timetable, vehicles, config)
    if args.speed < 0 or args.speed != args.speed or args.speed == float("inf"):
      raise ValueError("speed must be finite and nonnegative")
    incidents = load_incidents(args.scenario, services, config)
    if args.command == "random-scenario":
      events = random_events(services, config, args.seed, args.count)
      Path(args.out).mkdir(parents=True, exist_ok=True)
      json_write(Path(args.out) / "scenario.json", events)
      print(f"Scenario: {Path(args.out) / 'scenario.json'}; seed={args.seed}")
    elif args.command == "random-compare":
      result = random_comparison(services, config, args.seeds, args.count, args.out, args.display)
      print(json.dumps(result, ensure_ascii=False, indent=2))
    elif args.command == "random-departure-compare":
      result = random_departure_comparison(services, config, args.seeds, args.out, args.display)
      print(json.dumps(result, ensure_ascii=False, indent=2))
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
