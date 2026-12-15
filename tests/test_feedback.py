"""피드백 반영분(시간표 추종 속도, FCFS/Beam 역할, 무작위 지연 비교) 테스트."""
import csv
import tempfile
import unittest
from pathlib import Path

import target  # noqa: F401  구현 폴더를 import 경로에 넣는다
from rail_dispatch.config import Config, VEHICLES
from rail_dispatch.io import Service
from rail_dispatch.physics import World
from rail_dispatch.cli import run, random_events, random_comparison

# 이 파일은 왕십리->청량리 모델(PBL2_feedback)용이다. 용산->청량리 모델에서는 test_route_world.py가 같은 성질을 검사한다.
OLD_MODEL = not hasattr(World, "make_path")
SMALL_BEAM = dict(lookahead_s=70, beam_width=2, departure_window_s=5, min_update_s=15, max_update_s=30)


def service(ident="A", kind="GYEONGUI", dep=100, lane="main", stop=True, delay=0):
  return Service(ident, kind, dep, dep + 145, stop, lane, VEHICLES[kind],
                 {"KTX": 3, "ITX": 2}.get(kind, 1), 80, delay)


def finish(world, limit=3000):
  for _ in range(limit):
    if world.done():
      return
    world.prepare()
    world.advance()
  raise AssertionError("World did not finish")


@unittest.skipUnless(OLD_MODEL, "왕십리->청량리 모델 전용")
class SpeedPolicyTests(unittest.TestCase):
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


@unittest.skipUnless(OLD_MODEL, "왕십리->청량리 모델 전용")
class PolicyRoleTests(unittest.TestCase):
  def test_fcfs_is_default_policy_without_search(self):
    services = [service("A"), service("B", dep=130, delay=60)]
    with tempfile.TemporaryDirectory() as folder:
      world, scheduler, totals = run(services, Config(), [], folder, "fcfs", "quiet")
      self.assertEqual(totals["searches"], 0)
      self.assertEqual(scheduler.deviations, [])
      self.assertEqual(set(world.modes.values()), {"timetable"})
      self.assertTrue((Path(folder) / "deviations.json").exists())

  def test_beam_replans_on_detected_delay(self):
    services = [service("A"), service("B", dep=130, delay=60)]
    with tempfile.TemporaryDirectory() as folder:
      world, scheduler, totals = run(services, Config(**SMALL_BEAM), [], folder, "beam", "quiet")
      self.assertTrue(any("DELAY_DETECTED" in h["reasons"] for h in scheduler.history))
      self.assertIn("B", scheduler.delayed)
      self.assertNotIn("A", scheduler.delayed)
      for item in scheduler.deviations:
        self.assertIn(item["kind"], ("order", "hold", "speed"))

  def test_beam_keeps_default_policy_when_nothing_to_gain(self):
    services = [service("A"), service("B", dep=400)]
    with tempfile.TemporaryDirectory() as folder:
      world, scheduler, totals = run(services, Config(**SMALL_BEAM), [], folder, "beam", "quiet")
      self.assertEqual(scheduler.deviations, [])
      self.assertEqual(set(world.modes.values()), {"timetable"})


@unittest.skipUnless(OLD_MODEL, "왕십리->청량리 모델 전용")
class RandomDelayTests(unittest.TestCase):
  def test_random_events_reproducible(self):
    services = [service("A"), service("B", dep=200), service("C", dep=300)]
    first = random_events(services, Config(), 7, 2)
    self.assertEqual(first, random_events(services, Config(), 7, 2))
    self.assertEqual(len({e["train_id"] for e in first}), 2)

  def test_random_comparison_table(self):
    services = [service("A"), service("S", "SUIN", 120, "suin")]
    with tempfile.TemporaryDirectory() as folder:
      result = random_comparison(services, Config(**SMALL_BEAM), [1, 2], 1, folder)
      self.assertEqual(result["seeds"], [1, 2])
      with (Path(folder) / "random_comparison.csv").open(encoding="utf-8-sig") as stream:
        self.assertEqual(len(list(csv.DictReader(stream))), 2)
      self.assertTrue((Path(folder) / "seed_2" / "scenario.json").exists())


if __name__ == "__main__":
  unittest.main()
