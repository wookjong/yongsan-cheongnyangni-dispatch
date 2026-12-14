import csv
import json
import math
import random
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

from rail_dispatch.config import Config, VEHICLES, load_config
from rail_dispatch.io import Service, seconds, load_timetable, load_incidents
from rail_dispatch.physics import World, Unsafe, motion, stop_distance
from rail_dispatch.search import Scheduler, Plan
from rail_dispatch.cli import run, random_events, random_comparison


def service(ident="A", kind="GYEONGUI", dep=100, lane="main", stop=True, delay=0):
  return Service(ident, kind, dep, dep + 145, stop, lane, VEHICLES[kind],
                 {"KTX": 3, "ITX": 2}.get(kind, 1), 80, delay)


def finish(world, limit=3000):
  frames = []
  while not world.done() and len(frames) < limit:
    world.prepare()
    world.advance()
    frames.append({i: (t.x, t.v, t.state) for i, t in world.trains.items()})
  if not world.done():
    raise AssertionError("World did not finish")
  return frames


class InputTests(unittest.TestCase):
  def test_times_and_midnight(self):
    self.assertEqual(seconds("24:01:05"), 86465)
    self.assertEqual(seconds("08:20"), 30000)
    for value in ("08:60:00", "nan", "-1", "08:00:60"):
      with self.assertRaises(ValueError):
        seconds(value)

  def test_priority_and_lane_defaults(self):
    with tempfile.TemporaryDirectory() as folder:
      path = Path(folder) / "t.csv"
      path.write_text("train_id,train_type,scheduled_departure,scheduled_arrival,stops_wangsimni\nK,KTX,08:00,08:03,0\nS,SUIN,08:01,08:04,1\n", encoding="utf-8-sig")
      services = load_timetable(path, VEHICLES, Config())
      self.assertEqual((services[0].weight, services[1].weight), (3, 1))
      self.assertEqual((services[0].lane, services[1].lane), ("main", "suin"))

  def test_config_rejects_bad_step_and_speed(self):
    for config in (Config(dt_s=2), Config(line_speed_kmh=100), Config(beam_width=0), Config(safety_margin_m=-1)):
      with self.assertRaises(ValueError):
        config.validate()


class PhysicsTests(unittest.TestCase):
  def test_exact_accelerate_and_cruise(self):
    distance, speed = motion(0, 1, 2, 2, 1)
    self.assertAlmostEqual(distance, 1.75)
    self.assertEqual(speed, 1)

  def test_exact_brake_and_hold(self):
    distance, speed = motion(1, 0, 2, 2, 1)
    self.assertAlmostEqual(distance, 0.5)
    self.assertEqual(speed, 0)
    self.assertEqual(stop_distance(10, 1, 2, 5), 75)

  def test_tail_spans_blocks(self):
    world = World([service()], Config())
    train = world.trains["A"]
    train.x = 250
    self.assertEqual(world.body(train), {("ROUTE", 0), ("ROUTE", 1)})
    train.x = 360
    self.assertEqual(world.body(train), {("ROUTE", 1)})

  def test_immediate_release_including_old_reservation(self):
    world = World([service()], Config())
    train = world.trains["A"]
    train.state, train.x = "RUNNING", 250
    world.resources()
    world.reserved = dict(world.occupied)
    self.assertFalse(world.free_for(("ROUTE", 0), "B"))
    train.x = 361
    world.resources()
    self.assertTrue(world.free_for(("ROUTE", 0), "B"))
    self.assertTrue(any(e["event"] == "BLOCK_RELEASE" for e in world.events))

  def test_unsafe_candidate_rejected_before_movement(self):
    world = World([service()], Config())
    train = world.trains["A"]
    train.state, train.x, train.v = "RUNNING", 100, 20
    with self.assertRaises(Unsafe):
      world.proposed_motion(train, 110, 80)
    self.assertEqual(train.x, 100)

  def test_single_stops_and_exit_tail_clearance(self):
    world = World([service()], Config())
    frames = finish(world)
    train = world.trains["A"]
    self.assertGreater(train.arrived, train.entered)
    self.assertGreater(train.cleared, train.arrived + world.config.exit_dwell_s)
    self.assertTrue(any(frame["A"][2] == "DWELL" and frame["A"][1] == 0 for frame in frames))
    self.assertFalse(world.occupied)
    self.assertFalse(world.reserved)

  def test_solo_acceleration_and_station_braking_no_catchup(self):
    world = World([service()], Config())
    events = []
    while not world.done():
      world.prepare()
      world.advance()
      events.extend(world.events)
    self.assertFalse(any(e["event"] in ("CATCH_UP", "ENTRY_BLOCKED") for e in events))

  def test_solo_incident_braking_no_catchup(self):
    incident = {"train_id": "A", "kind": "stop", "at_position_m": 500, "duration_s": 20, "event_id": 0}
    world = World([service()], Config(), [incident])
    events = []
    while not world.done():
      world.prepare()
      events.extend(world.events)
      world.advance()
      events.extend(world.events)
    self.assertTrue(any(e["event"] == "INCIDENT" for e in events))
    self.assertFalse(any(e["event"] == "CATCH_UP" for e in events))

  def test_real_leader_constraint_fires_once_while_continuous(self):
    world = World([service("L"), service("F", dep=101)], Config())
    leader, follower = world.trains["L"], world.trains["F"]
    for train in (leader, follower):
      train.state = "RUNNING"
      train.entered = 100
    leader.x, leader.v, leader.stop_remaining = 600, 0, 60
    follower.x, follower.v = 180, 15
    world.entry_sequence = ["L", "F"]
    world.resources()
    events = []
    for _ in range(30):
      world.prepare()
      world.advance()
      events.extend(world.events)
    following = [e for e in events if e["event"] == "CATCH_UP" and e["train_id"] == "F"]
    self.assertEqual(len(following), 1)
    self.assertEqual(following[0]["blocking_train"], "L")

  def test_pass_train_brakes_without_teleporting(self):
    world = World([service("G", dep=100), service("K", "KTX", dep=102, stop=False)], Config())
    frames = finish(world)
    previous = None
    saw_approach = False
    for frame in frames:
      x, v, state = frame["K"]
      if state == "APPROACH":
        saw_approach = True
      if previous is not None and previous[2] not in ("PENDING", "DONE") and state != "DONE":
        self.assertLessEqual(abs(v - previous[1]), max(0.5, 0.7) + 1e-5)
        self.assertGreaterEqual(x, previous[0])
      previous = frame["K"]
    self.assertTrue(saw_approach)
    self.assertEqual(world.entry_sequence, ["G", "K"])

  def test_stop_event_and_no_future_knowledge(self):
    incident = {"train_id": "A", "kind": "stop", "at_position_m": 500, "duration_s": 60, "event_id": 0}
    world = World([service()], Config(), [incident])
    prediction = world.clone()
    finish(prediction)
    finish(world)
    self.assertEqual(prediction.triggered, set())
    self.assertEqual(world.triggered, {0})
    self.assertGreater(world.trains["A"].arrived, prediction.trains["A"].arrived + 60)

  def test_timetable_policy_keeps_schedule_without_delay(self):
    world = World([service()], Config())
    finish(world)
    train = world.trains["A"]
    self.assertLessEqual(abs(train.arrived - train.service.arrival), 10)
    self.assertLess(max(t.target_kmh for t in world.trains.values()), 80)

  def test_timetable_policy_recovery_limit(self):
    def running_time(config, delay):
      world = World([service(delay=delay)], config)
      finish(world)
      return world.trains["A"].arrived - world.trains["A"].entered
    on_time = running_time(Config(), 0)
    # 기본 회복 상한(max(45 km/h, 시간표 순항속도))에서는 늦어도 시간표보다 빨리 달려 따라잡지 않는다.
    self.assertLessEqual(abs(running_time(Config(), 60) - on_time), 5)
    # 회복 상한을 올리면 늦은 열차만 빨리 달린다.
    self.assertLess(running_time(Config(recovery_speed_kmh=90), 60), on_time - 20)
    self.assertLessEqual(abs(running_time(Config(recovery_speed_kmh=90), 0) - on_time), 1)

  def test_departure_delay_no_early_entry(self):
    world = World([service(delay=120)], Config())
    finish(world)
    self.assertGreaterEqual(world.trains["A"].entered, 220)

  def test_dense_random_safety_independent_oracle(self):
    for seed in range(4):
      rng = random.Random(seed)
      services = []
      departure = 100.0
      for i in range(12):
        kind = rng.choice(list(VEHICLES))
        departure += rng.randint(1, 35)
        services.append(service(str(i), kind, departure, "suin" if kind == "SUIN" else "main", kind in ("GYEONGUI", "SUIN")))
      world = World(services, Config())
      frames = finish(world, 6000)
      for frame in frames:
        occupied = {}
        for ident, (x, v, state) in frame.items():
          if state in ("PENDING", "DONE"):
            continue
          spec = world.trains[ident].service
          self.assertLessEqual(v, 25 + 1e-6)
          # Separate oracle uses interval overlap, not World.body().
          tail = x - spec.vehicle.length_m
          for block in range(-20, 20):
            if x > block * 200 + 1e-6 and tail < (block + 1) * 200 - 1e-6:
              key = (spec.lane if block < 0 else "ROUTE", block)
              self.assertNotIn(key, occupied, (seed, ident, key))
              occupied[key] = ident


class SearchTests(unittest.TestCase):
  def test_no_search_after_all_arrivals(self):
    world = World([service()], Config())
    world.trains["A"].arrived = world.t
    world.trains["A"].state = "DWELL"
    scheduler = Scheduler(world.config)
    self.assertEqual(scheduler.reasons(world), [])
  def test_only_distinct_lanes_can_reorder(self):
    services = [service("A", dep=100), service("B", "KTX", dep=110), service("S", "SUIN", dep=115, lane="suin")]
    world = World(services, Config())
    scheduler = Scheduler(world.config)
    plan = Plan(world.order, world.gates, world.modes)
    self.assertEqual(scheduler.eligible(world, plan, 0, set(world.order)), ["A", "S"])
    world.token = "A"
    self.assertEqual(scheduler.eligible(world, plan, 0, set(world.order)), ["A"])

  def test_terminal_cost_does_not_hide_waiting_train(self):
    world = World([service()], Config())
    scheduler = Scheduler(world.config)
    early = scheduler.cost(world, {"A"})
    world.t += 1000
    self.assertGreater(scheduler.cost(world, {"A"}), early + 1000)

  def test_clone_isolated(self):
    world = World([service()], Config())
    clone = world.clone()
    clone.trains["A"].x = 123
    clone.gates["A"] = 999
    self.assertEqual(world.trains["A"].x, 0)
    self.assertEqual(world.gates["A"], 100)

  def test_beam_run_and_layer_order(self):
    config = Config(lookahead_s=70, beam_width=2, departure_window_s=5, min_update_s=15, max_update_s=30)
    services = [service("A"), service("S", "SUIN", 120, "suin")]
    with tempfile.TemporaryDirectory() as folder:
      world, scheduler, totals = run(services, config, [], folder, "beam", "quiet")
      self.assertEqual(totals["completed"], 2)
      self.assertEqual(totals["safety_violations"], 0)
      self.assertLess(scheduler.search_count, world.step_count)
      self.assertTrue(any(len(h["layers"]) >= 4 for h in scheduler.history))
      for h in scheduler.history:
        if h["incumbent_cost"] is not None:
          self.assertLessEqual(h["cost"], h["incumbent_cost"] + 1e-5)
        for decision in h["departure_decisions"]:
          self.assertAlmostEqual(decision["offset_s"], decision["gate_s"] - decision["base_s"])
      self.assertTrue((Path(folder) / "search.jsonl").exists())

  def test_fcfs_is_default_policy_without_search(self):
    services = [service("A"), service("B", dep=130, delay=60)]
    with tempfile.TemporaryDirectory() as folder:
      world, scheduler, totals = run(services, Config(), [], folder, "fcfs", "quiet")
      self.assertEqual(totals["searches"], 0)
      self.assertEqual(scheduler.deviations, [])
      self.assertEqual(set(world.modes.values()), {"timetable"})
      self.assertTrue((Path(folder) / "deviations.json").exists())

  def test_beam_replans_on_detected_delay(self):
    config = Config(lookahead_s=70, beam_width=2, departure_window_s=5, min_update_s=15, max_update_s=30)
    services = [service("A"), service("B", dep=130, delay=60)]
    with tempfile.TemporaryDirectory() as folder:
      world, scheduler, totals = run(services, config, [], folder, "beam", "quiet")
      self.assertTrue(any("DELAY_DETECTED" in h["reasons"] for h in scheduler.history))
      self.assertIn("B", scheduler.delayed)
      self.assertNotIn("A", scheduler.delayed)
      for item in scheduler.deviations:
        self.assertIn(item["kind"], ("order", "hold", "speed"))

  def test_beam_keeps_default_policy_when_nothing_to_gain(self):
    config = Config(lookahead_s=70, beam_width=2, departure_window_s=5, min_update_s=15, max_update_s=30)
    services = [service("A"), service("B", dep=400)]
    with tempfile.TemporaryDirectory() as folder:
      world, scheduler, totals = run(services, config, [], folder, "beam", "quiet")
      self.assertEqual(scheduler.deviations, [])
      self.assertEqual(set(world.modes.values()), {"timetable"})

  def test_random_events_reproducible(self):
    services = [service("A"), service("B", dep=200), service("C", dep=300)]
    first = random_events(services, Config(), 7, 2)
    self.assertEqual(first, random_events(services, Config(), 7, 2))
    self.assertEqual(len({e["train_id"] for e in first}), 2)

  def test_random_comparison_table(self):
    config = Config(lookahead_s=70, beam_width=2, departure_window_s=5, min_update_s=15, max_update_s=30)
    services = [service("A"), service("S", "SUIN", 120, "suin")]
    with tempfile.TemporaryDirectory() as folder:
      result = random_comparison(services, config, [1, 2], 1, folder)
      self.assertEqual(result["seeds"], [1, 2])
      with (Path(folder) / "random_comparison.csv").open(encoding="utf-8-sig") as stream:
        self.assertEqual(len(list(csv.DictReader(stream))), 2)
      self.assertTrue((Path(folder) / "seed_2" / "scenario.json").exists())


if __name__ == "__main__":
  unittest.main()
