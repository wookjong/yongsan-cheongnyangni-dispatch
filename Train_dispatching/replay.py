"""Replay saved terminal snapshots without rerunning Beam Search."""
import argparse
import csv
import json
import math
import sys
import time
from itertools import groupby
from pathlib import Path


def snapshot_time(row):
  return float(row["time_s"])


def clock(value):
  value = int(value)
  return f"{value // 3600:02d}:{value // 60 % 60:02d}:{value % 60:02d}"


def main():
  parser = argparse.ArgumentParser(description="저장한 배차 시뮬레이션의 터미널 재생")
  parser.add_argument("run_directory")
  parser.add_argument("--speed", type=float, default=20)
  parser.add_argument("--log", action="store_true")
  args = parser.parse_args()
  if not math.isfinite(args.speed) or args.speed < 0:
    parser.error("speed must be finite and nonnegative")
  root = Path(args.run_directory)
  config = json.loads((root / "effective_config.json").read_text(encoding="utf-8"))
  vehicles = json.loads((root / "effective_vehicles.json").read_text(encoding="utf-8"))
  searches = [json.loads(line) for line in (root / "search.jsonl").read_text(encoding="utf-8").splitlines()]
  with (root / "trajectory.csv").open(encoding="utf-8-sig", newline="") as stream:
    frames = [(t, list(rows)) for t, rows in groupby(csv.DictReader(stream), key=snapshot_time)]
  last_time, search_index = None, -1
  live = not args.log and sys.stdout.isatty()
  if live:
    from rail_dispatch.output import Terminal
    Terminal("live")
  for now, rows in frames:
    if args.speed > 0 and last_time is not None:
      time.sleep(max(0, now - last_time) / args.speed)
    last_time = now
    while search_index + 1 < len(searches) and searches[search_index + 1]["time_s"] <= now:
      search_index += 1
    if live:
      print("\033[2J\033[H", end="")
    print(f"REPLAY | WANGSIMNI > CHEONGNYANGNI | {clock(now)}")
    owners = []
    block_size = config["block_length_m"]
    for block in range(round(config["route_length_m"] / block_size)):
      owner = "."
      for row in rows:
        x = float(row["position_m"])
        tail = x - vehicles[row["train_id"]]["length_m"]
        if x > block * block_size + 1e-4 and tail < (block + 1) * block_size - 1e-4:
          owner = row["train_id"]
      owners.append(f"{owner[:6]:>6}")
    print("BLOCK " + " ".join(f"{i + 1:>6}" for i in range(len(owners))))
    print("OWNER " + " ".join(owners))
    print("TRAIN         STATE         POS(m)   SPEED   TARGET   AUTH(m)")
    for row in rows:
      print(f"{row['train_id']:<13} {row['state']:<12} {float(row['position_m']):>8.1f} "
            f"{float(row['speed_kmh']):>7.1f} {float(row['target_kmh']):>8.1f} {float(row['authority_m']):>9.0f}")
    if search_index >= 0:
      search = searches[search_index]
      print(f"LAST PLAN {clock(search['time_s'])} | cost={search['cost']:.2f} | candidates={search['evaluations']} | reasons={','.join(search['reasons'])}")
    print("Replay shows sampled occupancy; reservations are recorded in the live run.", flush=True)


if __name__ == "__main__":
  main()
