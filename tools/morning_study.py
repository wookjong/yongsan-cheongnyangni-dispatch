"""Run paired 07:00–10:00 weekday scenarios from the repository root."""
import csv
import multiprocessing
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path
from statistics import mean
from tempfile import TemporaryDirectory

from rail_dispatch.cli import random_departure_services, run
from rail_dispatch.config import load_config
from rail_dispatch.io import load_timetable

ROOT = Path("runs/random_departure_study")
SEEDS = range(11, 21)
POLICIES = ("none", "sb", "both")


def simulate(pair):
    seed, policy = pair
    config, vehicles = load_config(ROOT / "experiment_config.json")
    config = replace(config, allow_overtake=policy != "none", allow_ws_overtake=policy == "both")
    services = load_timetable("examples/real_weekday_dn.csv", vehicles, config)
    batch = [s for s in services if 7 * 3600 <= s.departure < 10 * 3600]
    delayed = random_departure_services(batch, config, seed)
    with TemporaryDirectory() as folder:
        world, _, totals = run(delayed, config, [], folder, "beam", "quiet")
    if totals["completed"] != len(batch) or totals["safety_violations"]:
        raise RuntimeError(f"Incomplete or unsafe simulation for seed {seed}, policy {policy}")
    rows = []
    for s in delayed:
        train = world.trains[s.id]
        rows.append(dict(seed=seed, policy=policy, train_id=s.id, train_type=s.kind,
                         scheduled_departure_s=s.departure, input_s=s.departure_delay_s,
                         departure_s=train.entered - s.departure,
                         arrival_s=max(0, train.arrived - s.arrival),
                         sb=train.service.loop, ws=train.service.ws_wait_s is not None))
    print(seed, policy, totals["wall_s"], totals["deviations"], flush=True)
    return rows


def save(name, rows):
    with (ROOT / name).open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def summarize(rows):
    """Compare positive arrival lateness only for matched train and seed inputs."""
    inputs = {policy: {} for policy in POLICIES}
    for row in rows:
        key = row["seed"], row["train_id"]
        group = inputs[row["policy"]]
        if key in group:
            raise ValueError(f"Duplicate train in one policy: {key}")
        group[key] = row["train_type"], row["input_s"]
    if not rows or any(group != inputs["none"] for group in inputs.values()):
        raise ValueError("Policies must use identical trains and sampled delays")
    seeds = sorted({r["seed"] for r in rows})
    kinds = sorted({r["train_type"] for r in rows})
    summary = []
    for seed in (*seeds, "all"):
        for kind in (*kinds, "all"):
            group = [r for r in rows if seed in ("all", r["seed"]) and kind in ("all", r["train_type"])]
            if not group:
                continue
            data = {p: [r for r in group if r["policy"] == p] for p in POLICIES}
            delays = {p: mean(r["arrival_s"] for r in data[p]) for p in POLICIES}
            summary.append(dict(seed=seed, train_type=kind, count=len(data["none"]),
                                input_s=mean(r["input_s"] for r in data["none"]),
                                none_s=delays["none"], sb_s=delays["sb"], both_s=delays["both"],
                                ws_change_s=delays["both"] - delays["sb"],
                                overall_change_s=delays["both"] - delays["none"]))
    return summary


def main():
    pairs = [(seed, policy) for seed in SEEDS for policy in POLICIES]
    with ProcessPoolExecutor(max_workers=12, mp_context=multiprocessing.get_context("spawn")) as pool:
        rows = [row for group in pool.map(simulate, pairs) for row in group]
    summary = summarize(rows)
    save("morning_trains.csv", rows)
    save("morning_by_type.csv", summary)


if __name__ == "__main__":
    main()
