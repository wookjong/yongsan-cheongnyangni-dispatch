"""용산->청량리로 넓힌 World(진입·지연·선로 수·승강장·대피선)와 Beam 연결 테스트.

팀 원본 tests/test_simulator.py(왕십리->청량리 모델)의 검사를 새 경로로 옮긴 것과 확장 모델의 edge case를 함께 둔다.
"""
import random
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

from rail_dispatch.cli import (run, random_comparison, random_departure_comparison,
                               random_departure_services, random_events)
from rail_dispatch.config import Config, VEHICLES, effective_weight
from rail_dispatch.io import Service, load_timetable
from rail_dispatch.physics import Unsafe, World
from rail_dispatch.search import Plan, Scheduler
from rail_dispatch.output import station_deviation
from rail_dispatch.track import conflict_map, load_track

# 모델 동작 검사는 실측 보정(observed_*)을 끈 계획 그대로의 설정으로 한다. 보정은 따로 검사한다.
CONFIG = Config(observed_recovery=False, observed_dwell=False)
SMALL_BEAM = replace(CONFIG, lookahead_s=70, beam_width=2, departure_window_s=5, min_update_s=15, max_update_s=30)


def service(ident="A", kind="GYEONGUI", dep=100, slack=30, delay=0, track=None, **route):
  # 예정 도착 = 출발 + 45 km/h 추정 주행시간(정차 포함) + slack 이다.
  draft = Service(ident, kind, dep, dep + 1e6, VEHICLES[kind], {"KTX": 3, "ITX": 2}.get(kind, 1),
                  departure_delay_s=delay, **route)
  world = World([draft], CONFIG, track=track)
  run_s = world.remaining_estimate(world.trains[ident], CONFIG.base_speed_kmh, entry=True)
  return replace(draft, arrival=dep + round(run_s) + slack)


def finish(world, limit=6000):
  # 매 단계 위치·속도·상태와 점유 선로를 기록하며 끝까지 돌린다.
  frames, events = [], []
  while not world.done() and len(frames) < limit:
    world.prepare()
    events.extend(world.events)
    world.advance()
    events.extend(world.events)
    frames.append(({i: (t.x, t.v, t.state) for i, t in world.trains.items()}, dict(world.occupied)))
  if not world.done():
    raise AssertionError("World did not finish")
  return frames, events


def oracle_body(world, ident, x):
  # World.body()를 쓰지 않는 독립 검사: 경로 Segment 구간과 열차 [후미, 앞머리]의 겹침이다.
  path = world.paths[ident]
  front = x + path.offset
  tail = front - world.trains[ident].service.vehicle.length_m
  starts = path.route.starts
  return {s.id for i, s in enumerate(path.route.segments) if front > starts[i] + 1e-6 and tail < starts[i + 1] - 1e-6}


class TrackCountTests(unittest.TestCase):
  def test_track_resource_counts(self):
    world = World([service("G"), service("K", "KTX"), service("I", "ITX"), service("S", "SUIN")], CONFIG)
    main = [s for s in world.paths["G"].route.segments if s.kind == "block"]
    self.assertEqual(len(main), 54)  # 이촌·한남·옥수·응봉 승강장 선로 200 m씩을 뺀 수
    self.assertEqual(sum(s.kind == "approach" for s in world.paths["K"].route.segments), 16)
    # 왕십리-청량리 2.4 km에서 연결선·분기 구간(100 m씩 4개)과 청량리 승강장(200 m)을 뺀 1.8 km다.
    self.assertEqual(sum(s.kind == "block" for s in world.paths["S"].route.segments), 9)
    ids = [s.id for s in world.paths["G"].route.segments]
    self.assertTrue({"IC-DN", "HN-DN", "OS-DN", "EB-DN"} <= set(ids))
    self.assertEqual([s.id for s in world.paths["S"].route.segments][:3], ["WS-BD-3", "L_WS", "J_WS:L>DN"])
    self.assertEqual([s.id for s in world.paths["S"].route.segments][-2:], ["J_CR:BDLINK", "CR-BD"])
    track = world.track
    self.assertEqual(len(track["origins"]), 3)
    self.assertEqual(len(track["terminal"]["platforms"]), 3)
    self.assertEqual({track["loops"]["SB"]["main"], track["loops"]["SB"]["loop"]}, {"SB-DN-MAIN", "SB-DN-LOOP"})
    # 진입 역은 용산과 왕십리(수인분당) 두 곳이고, x=0의 절대 위치가 각 역 위치다.
    self.assertEqual({p.merge for p in world.paths.values()}, {"YS", "WS"})
    self.assertEqual((world.trains["G"].base, world.trains["S"].base), (0, 10300))

  def test_default_stops_and_dwell(self):
    world = World([service("G"), service("I", "ITX"), service("K", "KTX"), service("X", stops=())], CONFIG)
    self.assertEqual(world.paths["G"].stops, (1900, 3600, 5500, 7100, 8900, 10300))
    self.assertEqual(world.paths["I"].stops, (7100, 10300))
    self.assertEqual((world.paths["K"].stops, world.paths["X"].stops), ((), ()))
    self.assertEqual((world.paths["G"].terminal_s, world.paths["K"].terminal_s), (30, 120))


class EntryTests(unittest.TestCase):
  def test_solo_commuter_stops_everywhere_on_time(self):
    world = World([service()], CONFIG)
    frames, events = finish(world)
    train = world.trains["A"]
    self.assertLessEqual(abs(train.entered - 100), 1)
    self.assertLessEqual(abs(train.arrived - train.service.arrival), 10)
    self.assertEqual([e["position_m"] for e in events if e["event"] == "STOP"], list(world.paths["A"].stops))
    self.assertFalse(any(e["event"] in ("CATCH_UP", "ENTRY_BLOCKED") for e in events))
    self.assertFalse(world.occupied or world.reserved)

  def test_ktx_starts_stopped_at_seoul_and_passes_yongsan(self):
    world = World([service("K", "KTX")], CONFIG)
    train = world.trains["K"]
    self.assertEqual(train.x, -3400)
    self.assertLess(train.spawn_at, train.ready - 200)
    frames, events = finish(world)
    first = next(f[0]["K"] for f in frames if f[0]["K"][2] == "APPROACH")
    self.assertLess(first[1], 2.0)  # 서울역 정지 출발
    at_yongsan = [f[0]["K"] for f in frames if -5 < f[0]["K"][0] < 5]
    self.assertTrue(at_yongsan and min(v for _, v, _ in at_yongsan) > 3)  # 용산 승강장 없이 통과
    self.assertGreaterEqual(train.entered, train.ready - 0.01)
    self.assertLessEqual(abs(train.arrived - train.service.arrival), 15)

  def test_departure_delay_no_early_entry(self):
    for kind in ("GYEONGUI", "KTX", "SUIN"):
      world = World([service("A", kind, delay=120)], CONFIG)
      finish(world)
      self.assertGreaterEqual(world.trains["A"].entered, 220 - 0.01, kind)

  def test_yongsan_entry_routes_conflict(self):
    # 용산선 경의중앙과 용산 시발 ITX가 같은 시각에 출발하면 진로가 충돌해 한 열차만 먼저 나간다.
    world = World([service("G", dep=100), service("I", "ITX", dep=100)], CONFIG)
    frames, events = finish(world)
    pairs = conflict_map(world.track)
    for _, occupied in frames:
      for key in occupied:
        self.assertFalse(any(other in occupied and occupied[other] != occupied[key] for other in pairs.get(key, ())))
    entries = sorted(world.trains.values(), key=lambda t: t.entered)
    self.assertGreater(entries[1].entered - entries[0].entered, 5)

  def test_merge_points_have_separate_tokens(self):
    # 용산 열차가 늦어도 왕십리 수인분당 합류는 기다리지 않는다(진입 역마다 순서가 따로다).
    world = World([service("G", dep=100, delay=300), service("S", "SUIN", dep=150)], CONFIG)
    finish(world)
    self.assertLessEqual(abs(world.trains["S"].entered - 150), 1)
    self.assertGreater(world.trains["G"].entered, world.trains["S"].entered)

  def test_same_origin_keeps_timetable_order(self):
    world = World([service("G1", dep=100, delay=200), service("G2", dep=160)], CONFIG)
    finish(world)
    self.assertEqual(world.entry_sequence, ["G1", "G2"])

  def test_suin_merge_conflicts_with_main_at_wangsimni(self):
    # 같은 시각에 왕십리 본선 진로와 수인분당 연결선 진로를 함께 쓰지 않는다.
    lead = service("G", dep=100)
    world = World([lead, service("S", "SUIN", dep=lead.departure + 1290)], CONFIG)
    frames, _ = finish(world)
    both = [o for _, o in frames if "J_WS:GJ>DN" in o and "J_WS:L>DN" in o]
    self.assertEqual(both, [])


class DelayTests(unittest.TestCase):
  def test_stop_incident_delays_follower(self):
    incident = {"train_id": "L", "kind": "stop", "at_position_m": 4500, "duration_s": 240, "event_id": 0}
    world = World([service("L", dep=100), service("F", dep=280)], CONFIG, [incident])
    frames, events = finish(world)
    catch = [e for e in events if e["event"] == "CATCH_UP" and e["train_id"] == "F"]
    self.assertTrue(catch)
    self.assertEqual(catch[0]["blocking_train"], "L")
    self.assertGreater(world.trains["L"].arrived - world.trains["L"].service.arrival, 200)
    self.assertGreater(world.trains["F"].arrived - world.trains["F"].service.arrival, 30)

  def test_stop_event_and_no_future_knowledge(self):
    incident = {"train_id": "A", "kind": "stop", "at_position_m": 6000, "duration_s": 60, "event_id": 0}
    world = World([service()], CONFIG, [incident])
    prediction = world.clone()
    finish(prediction)
    finish(world)
    self.assertEqual(prediction.triggered, set())
    self.assertEqual(world.triggered, {0})
    self.assertGreater(world.trains["A"].arrived, prediction.trains["A"].arrived + 50)

  def test_slow_order_caps_speed(self):
    incident = {"train_id": "K", "kind": "slow", "at_position_m": 2000, "duration_s": 120, "speed_kmh": 30, "event_id": 0}
    world = World([service("K", "KTX")], CONFIG, [incident])
    frames, _ = finish(world)
    self.assertGreater(world.trains["K"].arrived - world.trains["K"].service.arrival, 10)

  def test_recovery_limit_on_full_route(self):
    def late(config, delay):
      world = World([service(delay=delay)], config)
      finish(world)
      return world.trains["A"].arrived - world.trains["A"].service.arrival
    # 기본 회복 상한 45 km/h는 시간표 속도와 같아 여유(slack 30 s)만큼만 줄이고, 90이면 더 줄인다.
    self.assertGreaterEqual(late(CONFIG, 120), 85)
    self.assertLess(late(replace(CONFIG, recovery_speed_kmh=90), 120), 60)

  def test_impossible_timetable_runs_late_without_error(self):
    # 시간표가 불가능하면 시간표 순항속도가 최고속도가 되어 그 속도로 달리고, 늦게 도착한다.
    tight = replace(service(), arrival=service().departure + 300)
    world = World([tight], CONFIG)
    frames, _ = finish(world)
    self.assertGreater(world.trains["A"].arrived, tight.arrival + 400)
    self.assertLessEqual(max(f[0]["A"][1] for f in frames), CONFIG.line_speed_kmh / 3.6 + 1e-6)


def station_times(world, frames, ident):
  # 궤적에서 역마다 앞머리가 닿은 시각과 떠난 시각이다. frames[i]는 world.start + i + 1 초의 상태다.
  path, result = world.paths[ident], {}
  for code in world.track["stations"]:
    if code not in path.route.stops or path.route.stops[code] < path.offset:
      continue
    x = path.route.stops[code] - path.offset
    steps = [i for i, (state, _) in enumerate(frames) if abs(state[ident][0] - x) < 0.05 and state[ident][2] != "PENDING"]
    passed = next(i for i, (state, _) in enumerate(frames) if state[ident][0] >= x - 0.05)
    t0 = world.start + 1
    result[code] = (t0 + passed, t0 + (steps[-1] if steps else passed))
  return result


class TimetableTests(unittest.TestCase):
  # 역별 시간표 시각(times)을 주면 그 시각점을 차례로 맞추고, 정차역에서 예정 출발 전에 떠나지 않는다.
  def test_follows_station_times_and_holds(self):
    free = World([service("A")], CONFIG)
    frames, _ = finish(free)
    base = station_times(free, frames, "A")
    # 옥수 출발을 2분 늦춘 시간표: 옥수 이전은 그대로, 옥수 이후는 2분씩 늦다.
    times = tuple((c, base[c][1] + (120 if c in ("OS", "EB", "WS") else 0)) for c in ("IC", "SB", "HN", "OS", "EB", "WS"))
    a = replace(service("A"), times=times, arrival=service("A").arrival + 120)
    world = World([a], CONFIG)
    frames, _ = finish(world)
    got = station_times(world, frames, "A")
    for code, depart in times:
      self.assertGreaterEqual(got[code][1], depart - 1, code)  # 일찍 떠나지 않는다
      self.assertLessEqual(got[code][1], depart + 10, code)
    self.assertLessEqual(abs(world.trains["A"].arrived - a.arrival), 10)
    # 시간표 추종 속도라서 옥수에 2분 일찍 와서 기다리지 않고, 앞 구간을 천천히 달린다.
    self.assertLess(got["OS"][1] - got["OS"][0], 60)

  def test_uneven_real_timetable_kept(self):
    # 실제 시간표는 역 사이마다 배정 시간이 고르지 않다. 회복 상한을 구간별 시간표 속도로 두므로 혼자 달리면 정시다.
    services = load_timetable(Path(__file__).resolve().parents[1] / "examples" / "real_weekday_dn.csv", VEHICLES, CONFIG)
    self.assertEqual(len(services), 139)  # KTX-이음 병결 6쌍은 한 열차(길이 301 m), ITX 회송 2편·화물 3편 포함
    # 화물은 혼자 달려도 통과역을 6~20 s 일찍 지난다(가감속이 약한 차량에서 시각점 추종 오차가 크다).
    for ident, per_station in (("K5003", 10), ("S2003", 10), ("3223", 20)):
      world = World([s for s in services if s.id == ident], CONFIG)
      finish(world)
      train = world.trains[ident]
      self.assertLessEqual(abs(train.arrived - train.service.arrival), 2, ident)
      self.assertLessEqual(abs(train.entered - train.service.departure), 2, ident)  # 서울역 접근 열차도 용산을 제시각에
      self.assertLessEqual(station_deviation(world, train), 6 * per_station, ident)

  def test_ktx_passing_time(self):
    free = World([service("K", "KTX")], CONFIG)
    frames, _ = finish(free)
    passing = station_times(free, frames, "K")["WS"][0] + 90
    k = replace(service("K", "KTX"), times=(("WS", passing),), arrival=service("K", "KTX").arrival + 90)
    world = World([k], CONFIG)
    frames, _ = finish(world)
    self.assertLessEqual(abs(station_times(world, frames, "K")["WS"][0] - passing), 10)
    self.assertLessEqual(abs(world.trains["K"].arrived - k.arrival), 10)

  def test_late_train_catches_next_point_not_by_waiting(self):
    # 늦은 열차는 정차역에서 기다릴 일이 없고, 시간표 시각점이 있어도 청량리 도착 지연은 시각점이 없을 때와 같다.
    free = World([service("A")], CONFIG)
    frames, _ = finish(free)
    times = tuple((c, d) for c, (_, d) in station_times(free, frames, "A").items() if c not in ("YS", "CR"))
    late = World([replace(service("A", delay=90), times=times)], CONFIG)
    finish(late)
    plain = World([service("A", delay=90)], CONFIG)
    finish(plain)
    self.assertLessEqual(abs(late.trains["A"].arrived - plain.trains["A"].arrived), 10)


class TrackUseTests(unittest.TestCase):
  def test_siding_exit_stays_reserved_for_passing_train_inside_braking_distance(self):
    for code, station in (("SB", 3600), ("WS", 10300)):
      with self.subTest(station=code):
        leader = service("G", loop=code == "SB", ws_wait_s=0 if code == "WS" else None)
        world = World([leader, service("K", "KTX", dep=220)], CONFIG)
        world.t = 1000
        world.entry_sequence = ["G", "K"]
        for train in world.trains.values():
          train.state = "RUNNING"
          train.entered = train.ready
        g, k = world.trains["G"], world.trains["K"]
        g.x = station
        g.next_stop = world.paths["G"].stops.index(station) + 1
        g.stop_until = world.t + 2
        k.x, k.v = station - 100, 18
        exit_id = world.track["loops"][code]["exit"]
        world.prepare()
        world.advance()
        self.assertEqual(world.reserved[exit_id], "K")
        # The dwell ends while the passing train still needs the junction.
        world.prepare()
        world.advance()
        self.assertEqual(world.reserved[exit_id], "K")
        self.assertEqual(g.x, station)
        finish(world)
        self.assertLess(k.arrived, g.arrived)
        self.assertNotIn(exit_id, world.reserved)

  def test_seobinggo_loop_lets_ktx_overtake(self):
    def arrivals(loop):
      world = World([service("G", dep=100, loop=loop), service("K", "KTX", dep=220, slack=-200)], CONFIG)
      finish(world)
      return world.trains["G"].arrived, world.trains["K"].arrived, world
    g, k, world = arrivals(True)
    self.assertLess(k, g)
    self.assertEqual(world.entry_sequence, ["G", "K"])
    g, k, _ = arrivals(False)
    self.assertGreater(k, g)

  def test_loop_wait_lets_later_ktx_pass(self):
    # 서빙고 대피선 대기(sb_wait_s)가 있으면 기본 정차 30 s 뒤에 오는 KTX도 먼저 보낸다. 대기는 예정 도착에 들어 있다.
    def run_pair(wait):
      g = service("G", dep=100, loop=True, loop_wait_s=wait)
      world = World([g, service("K", "KTX", dep=310)], CONFIG)
      finish(world)
      return world
    world = run_pair(180)
    g, k = world.trains["G"], world.trains["K"]
    self.assertLess(k.arrived, g.arrived)
    self.assertLessEqual(abs(k.arrived - k.service.arrival), 10)
    self.assertLessEqual(abs(g.arrived - g.service.arrival), 10)
    self.assertEqual(world.paths["G"].dwells[1], 30 + 180)
    k = run_pair(0).trains["K"]
    self.assertGreater(k.arrived - k.service.arrival, 30)

  def test_loop_waits_for_yield_train(self):
    # 기본안: 대피선 열차는 먼저 보내기로 한 열차(sb_yield)가 늦어도 서빙고를 지날 때까지 기다린다.
    def run_pair(yield_to):
      g = service("G", dep=100, loop=True, loop_wait_s=180, yield_to=yield_to)
      world = World([g, service("K", "KTX", dep=310, delay=240)], CONFIG)
      finish(world)
      return world.trains["G"], world.trains["K"]
    g, k = run_pair(("K",))
    self.assertLess(k.arrived, g.arrived)
    self.assertGreater(g.arrived - g.service.arrival, 30)
    g, k = run_pair(())
    self.assertLess(g.arrived, k.arrived)
    self.assertLessEqual(abs(g.arrived - g.service.arrival), 10)

  def test_yongsan_slow_zone(self):
    # 용산에서 출발하는 열차는 처음 800 m를 30 km/h 이하로 달린다. 통과하는 KTX에는 없다.
    world = World([service("G", delay=120), service("K", "KTX", dep=900)], CONFIG)
    frames, _ = finish(world)
    self.assertEqual((world.paths["G"].slow, world.paths["K"].slow), (((0.0, 800.0, 30),), ()))
    self.assertLessEqual(max(f[0]["G"][1] for f in frames if 0 <= f[0]["G"][0] < 800), 30 / 3.6 + 0.01)

  def test_observed_extra_dwell(self):
    # 설정 observed_dwell을 켜면 경의중앙은 실측 역별 추가 정차시간만큼 더 선다. 기본은 켜짐이다.
    def dwell_at_eungbong(observed):
      world = World([service("G")], replace(CONFIG, observed_dwell=observed))
      frames, _ = finish(world)
      eb = world.paths["G"].stops[4]
      stopped = sum(1 for f in frames if abs(f[0]["G"][0] - eb) < 0.01 and f[0]["G"][1] < 0.05)
      return stopped * CONFIG.dt_s, world.paths["G"].extras
    on, extras = dwell_at_eungbong(True)
    off, none = dwell_at_eungbong(False)
    self.assertTrue(Config().observed_dwell and Config().observed_recovery)
    self.assertEqual((extras, none), ((0, 2, 0, 2, 10, 0), (0,) * 6))
    self.assertAlmostEqual(on - off, 10, delta=CONFIG.dt_s)

  def test_observed_recovery(self):
    # 설정 observed_recovery를 켜면 늦은 열차도 시간표 속도보다 빨리 달리지 않는다(Beam의 recover 정책 포함).
    def top_speed(observed, mode, line=False):
      incident = {"train_id": "G", "kind": "departure", "duration_s": 120, "event_id": 0}
      world = World([service("G")], replace(CONFIG, observed_recovery=observed, beam_line_speed=line), [incident])
      world.modes["G"] = mode
      frames, _ = finish(world)
      world.planned_speed(world.trains["G"])
      planned = max(v for _, v in world.planned["G"])
      return max(f[0]["G"][1] for f in frames), planned
    fast, planned = top_speed(False, "recover")
    self.assertGreater(fast, planned + 1)
    for mode in ("timetable", "recover"):
      slow, planned = top_speed(True, mode)
      self.assertLessEqual(slow, planned + 0.1)
    # beam_line_speed를 켜면 Beam의 recover만 다시 선로 상한까지 올린다. 기본 정책(timetable)은 그대로다.
    self.assertGreater(top_speed(True, "recover", True)[0], planned + 1)
    slow, planned = top_speed(True, "timetable", True)
    self.assertLessEqual(slow, planned + 0.1)

  def test_cheongnyangni_platforms_are_independent(self):
    # 4번선에 경의중앙이 서 있어도 KTX는 3번선으로 들어간다. 같은 4번선은 앞 열차가 비울 때까지 기다린다.
    g = service("G", dep=100, terminal_dwell_s=600)
    k = service("K", "KTX", dep=g.arrival - 900)
    world = World([g, k], CONFIG)
    finish(world)
    gt, kt = world.trains["G"], world.trains["K"]
    self.assertTrue(gt.arrived < kt.arrived < gt.dwell_until)
    self.assertLessEqual(abs(kt.arrived - kt.service.arrival), 15)
    world = World([service("G1", dep=100, stops=()), service("G2", dep=130, stops=())], CONFIG)
    finish(world)
    self.assertGreaterEqual(world.trains["G2"].arrived, world.trains["G1"].cleared - 1)

  def test_suin_turnback_holds_platform(self):
    world = World([service("S1", "SUIN", dep=100), service("S2", "SUIN", dep=160)], CONFIG)
    finish(world)
    s1, s2 = world.trains["S1"], world.trains["S2"]
    self.assertAlmostEqual(s1.cleared - s1.arrived, 210, delta=1)
    self.assertGreaterEqual(s2.arrived, s1.cleared - 1)

  def test_wangsimni_turnback_track(self):
    # 왕십리 반복선에 들어간 수인분당은 정차+회차 시간 동안 반복선을 점유하고, 들어가는 동안 청량리행 합류 진로와 충돌한다.
    tb = service("T", "SUIN", dep=100, platform="WS-TB1")
    world = World([tb, service("S", "SUIN", dep=101), service("U", "SUIN", dep=400, platform="WS-TB1")], CONFIG)
    self.assertEqual([s.id for s in world.paths["T"].route.segments], ["WS-BD-3", "J_WS:TB1_IN", "WS-TB1"])
    frames, _ = finish(world)
    t, u = world.trains["T"], world.trains["U"]
    self.assertAlmostEqual(t.cleared - t.arrived, 30 + 180, delta=1)
    self.assertGreaterEqual(u.arrived, t.cleared - 1)  # 같은 반복선은 비울 때까지 기다린다
    both = [o for _, o in frames if "J_WS:TB1_IN" in o and ("L_WS" in o or "J_WS:L>DN" in o)]
    self.assertEqual(both, [])

  def test_platform_override(self):
    world = World([service("G", platform="CR-3")], CONFIG)
    self.assertEqual(world.paths["G"].route.segments[-1].id, "CR-3")
    finish(world)

  def test_freight_runs_like_a_train(self):
    # 화물은 서울역에서 접근해 용산을 지나고, 청량리 3번선에 120 s(승무원 교대) 선 뒤 사라진다.
    world = World([service("F", "FREIGHT")], CONFIG)
    finish(world)
    path, train = world.paths["F"], world.trains["F"]
    self.assertEqual((train.service.approach, path.through, path.route.segments[-1].id), ("seoul", False, "CR-3"))
    self.assertAlmostEqual(train.cleared - train.arrived, 120, delta=1)
    # 3번선(450 m)에 선 400 m 화물은 분기를 비워 4번선 진로를 막지 않는다.
    self.assertNotIn("J_CR:DN>3", world.body(train))

  def test_freight_has_lowest_default_weight(self):
    with tempfile.TemporaryDirectory() as folder:
      path = Path(folder) / "t.csv"
      path.write_text("train_id,train_type,scheduled_departure,scheduled_arrival\nF,화물,15:31:00,15:51:30\n", encoding="utf-8")
      self.assertEqual(load_timetable(path, VEHICLES, CONFIG)[0].weight, CONFIG.freight_weight)
    self.assertLess(CONFIG.freight_weight, CONFIG.commuter_weight)

  def test_itx_deadhead_passes_cheongnyangni(self):
    # ITX-청춘 회송은 용산 ITX 선로에서 출발해 중간역과 청량리를 서지 않고 지나간다.
    world = World([service("D", "ITX_DEAD")], CONFIG)
    frames, _ = finish(world)
    path = world.paths["D"]
    self.assertEqual((path.stops, path.through, world.trains["D"].service.origin), ((), True, "YS-TERM"))
    self.assertTrue(min(f[0]["D"][1] for f in frames if abs(f[0]["D"][0] - path.arrival_x) < 15) > 1)


class SafetyTests(unittest.TestCase):
  def test_dense_random_mix_independent_oracle(self):
    pairs = conflict_map(load_track())
    kinds = ["GYEONGUI", "ITX", "KTX", "SUIN"]
    for seed in range(3):
      rng = random.Random(seed)
      departure, services = 100.0, []
      for i in range(10):
        departure += rng.randint(20, 150)
        services.append(service(str(i), rng.choice(kinds), departure, loop=rng.random() < 0.3))
      world = World(services, CONFIG)
      frames, _ = finish(world, 20000)
      for state, _ in frames:
        held = {}
        for ident, (x, v, phase) in state.items():
          if phase in ("PENDING", "DONE"):
            continue
          self.assertLessEqual(v, 25 + 1e-6)
          for key in oracle_body(world, ident, x):
            self.assertNotIn(key, held, (seed, ident, key))
            held[key] = ident
        for key, owner in held.items():
          self.assertFalse(any(held.get(o, owner) != owner for o in pairs.get(key, ())), (seed, key))

  def test_stop_point_at_authority_end(self):
    # 왕십리에 서려는 경의중앙 앞에서 수인분당이 합류 진로를 잡아 이동권한이 승강장 끝에서 끊겨도 그 자리에 선다.
    # (합성 60분 시간표에서 G03이 이 경우였다. 전에는 반응거리 때문에 제동 불가로 중단됐다.)
    services = load_timetable(Path(__file__).parent / "data" / "route_sample_60min.csv", VEHICLES, CONFIG)
    world = World(services, CONFIG)
    finish(world, 20000)
    self.assertTrue(all(t.state == "DONE" for t in world.trains.values()))

  def test_unsafe_candidate_rejected_before_movement(self):
    world = World([service()], CONFIG)
    train = world.trains["A"]
    train.state, train.x, train.v = "RUNNING", 500, 20
    with self.assertRaises(Unsafe):
      world.proposed_motion(train, 510, 80)
    self.assertEqual(train.x, 500)

  def test_release_after_tail_passes(self):
    world = World([service()], CONFIG)
    train = world.trains["A"]
    train.state, train.x = "RUNNING", 200
    world.resources()
    self.assertFalse(world.free_for("YS>IC:B01", "B"))
    self.assertFalse(world.free_for("J_YS:TERM>DN", "B"))  # 용산 분기 진로는 아직 충돌
    train.x = 700
    world.resources()
    self.assertTrue(world.free_for("YS>IC:B01", "B"))
    self.assertTrue(world.free_for("J_YS:TERM>DN", "B"))
    self.assertTrue(any(e["event"] == "BLOCK_RELEASE" for e in world.events))


class SearchTests(unittest.TestCase):
  def test_only_distinct_lanes_can_reorder(self):
    services = [service("A", dep=100), service("B", dep=110), service("K", "KTX", dep=112), service("S", "SUIN", dep=115)]
    world = World(services, CONFIG)
    scheduler = Scheduler(world.config)
    plan = Plan(world.order, world.gates, world.modes)
    self.assertEqual(scheduler.eligible(world, plan, 0, set(world.order)), ["A", "K", "S"])
    world.tokens["YS"] = "A"
    self.assertEqual(scheduler.eligible(world, plan, 0, set(world.order)), ["A"])

  def test_clone_isolated(self):
    world = World([service()], CONFIG)
    clone = world.clone()
    clone.trains["A"].x = 123
    clone.tokens["YS"] = "A"
    self.assertEqual((world.trains["A"].x, world.tokens), (0, {}))

  def test_overtaking_candidate_uses_existing_loop_when_follower_is_blocked(self):
    world = World([service("G", dep=100), service("K", "KTX", dep=220, slack=-200)],
                  replace(CONFIG, allow_reorder=False))
    for _ in range(600):
      world.prepare()
      world.advance()
      if world.trains["K"].blocked:
        break
    self.assertTrue(world.trains["K"].blocked)
    scheduler = Scheduler(world.config)
    plan = Plan(list(world.order), dict(world.gates), dict(world.modes),
                loops={i: t.service.loop for i, t in world.trains.items()},
                loop_waits={i: t.service.loop_wait_s for i, t in world.trains.items()})
    candidates = scheduler.overtaking_candidates(world, plan, set(world.trains))
    self.assertEqual(len(candidates), 2)
    self.assertTrue(candidates[0].loops["G"])
    self.assertEqual(candidates[0].ws_waits, {})
    self.assertFalse(candidates[1].loops["G"])
    self.assertIn("G", candidates[1].ws_waits)
    self.assertNotEqual(candidates[1].key(), plan.key())
    self.assertEqual(plan.ws_waits, {})
    at_switch = world.clone()
    path = at_switch.paths["G"]
    entry = at_switch.track["loops"]["WS"]["entry"]
    at_switch.trains["G"].x = path.route.starts[path.route.ids.index(entry)] - path.offset
    self.assertEqual(scheduler.overtaking_candidates(at_switch, plan, set(world.trains)), [])
    disabled = Scheduler(replace(world.config, allow_overtake=False))
    self.assertEqual(disabled.overtaking_candidates(world, plan, set(world.trains)), [])
    self.assertIsNone(scheduler.predict(world, candidates[0], set(world.trains))[1])

  def test_freight_gets_long_departure_candidates(self):
    # Beam은 화물에 0~15분 출발 후보를, 다른 열차에는 0~20초(5초 간격) 후보를 준다.
    seen = {}
    for kind in ("FREIGHT", "GYEONGUI"):
      world = World([service("F", kind, dep=100)], SMALL_BEAM)
      world.prepare()
      scheduler = Scheduler(world.config)
      original = scheduler.prune

      def record(candidates, *args, kind=kind, original=original):
        seen.setdefault(kind, set()).update(round(p.gates["F"] - 100) for p in candidates)
        return original(candidates, *args)
      scheduler.prune = record
      scheduler.search(world, ["TEST"])
    self.assertTrue(set(SMALL_BEAM.freight_departure_offsets_s) <= seen["FREIGHT"])
    self.assertEqual(max(seen["GYEONGUI"]), SMALL_BEAM.departure_window_s)

  def test_wangsimni_pass_after_seobinggo(self):
    for enabled in (False, True):
      config = replace(CONFIG, workers=1, lookahead_s=50, beam_width=1, allow_ws_overtake=enabled)
      world = World([service("G"), service("K", "KTX", dep=550, slack=-200)], config)
      for _ in range(2000):
        world.prepare()
        if world.trains["K"].blocked and 4000 < world.trains["G"].x < 10000:
          break
        world.advance()
      else:
        self.fail("Expected a blocked follower before Wangsimni")
      scheduler = Scheduler(config)
      record = scheduler.search(world, ["blocked"])
      self.assertEqual("G" in record["ws_overtake_waits"], enabled)
      self.assertEqual("WS-DN-LOOP" in world.paths["G"].ids, enabled)
      self.assertIn("SB-DN-MAIN", world.paths["G"].ids)
      if enabled:
        self.assertEqual(record["overtake_comparison"]["selected"], "with_overtaking")
        self.assertTrue(any(d["kind"] == "overtake" and d["value"]["station"] == "WS"
                            for d in scheduler.deviations))
      finish(world)
      self.assertEqual(world.trains["K"].arrived < world.trains["G"].arrived, enabled)

  def test_independent_siding_waits(self):
    g = service("G", loop=True, loop_wait_s=12, ws_wait_s=47)
    path = World([g], CONFIG).paths["G"]
    self.assertEqual(path.dwells, (30, 42, 30, 30, 30, 77))
    # 추월을 꺼도 시간표의 서빙고 대피는 지키고, 운행 중 추월인 왕십리 대피만 없앤다.
    disabled = World([g], replace(CONFIG, allow_overtake=False)).paths["G"]
    self.assertEqual(disabled.dwells, (30, 42, 30, 30, 30, 30))
    self.assertIn("WS-GJ-DN", disabled.ids)

  def test_quadratic_time_weight_increases_with_lateness(self):
    self.assertEqual(effective_weight(2, 0, 60), 2)
    self.assertEqual(effective_weight(2, 60, 60), 4)
    self.assertEqual(effective_weight(2, 120, 60), 10)

  def test_terminal_cost_includes_full_route(self):
    world = World([service()], CONFIG)
    scheduler = Scheduler(world.config)
    early = scheduler.cost(world, {"A"})
    world.t += 1000
    self.assertGreater(scheduler.cost(world, {"A"}), early + 1000)
    pending = world.trains["A"]
    self.assertLessEqual(scheduler.predicted_delay(world, pending), 1000 + 60)

  def test_cost_counts_every_timed_station(self):
    # 역별 시각(times)이 있으면 Beam 비용은 출발·도착뿐 아니라 역마다 |출발·통과시각 - 예정시각|을 더한다.
    free = World([service("A")], CONFIG)
    frames, _ = finish(free)
    times = tuple((c, d) for c, (_, d) in station_times(free, frames, "A").items() if c not in ("YS", "CR"))
    world = World([replace(service("A"), times=times)], CONFIG)
    finish(world)
    train, scheduler = world.trains["A"], Scheduler(world.config)
    self.assertEqual(len(train.passed), 6)
    self.assertLessEqual(station_deviation(world, train), 6 * 2)
    on_time = scheduler.cost(world, {"A"})
    train.passed = tuple(t + 60 for t in train.passed)  # 중간역마다 1분 늦었다면
    self.assertAlmostEqual(scheduler.cost(world, {"A"}) - on_time, 6 * 60, delta=12)
    # 아직 출발 전이면 남은 역 시각을 예측한다: 1000초 늦게 출발하면 역마다 그만큼 늦는다고 본다.
    late = World([replace(service("A"), times=times)], CONFIG)
    late.t += 1000
    plain = World([service("A")], CONFIG)
    plain.t += 1000
    extra = Scheduler(late.config).cost(late, {"A"}) - Scheduler(plain.config).cost(plain, {"A"})
    self.assertGreater(extra, 6 * 900)

  def test_beam_keeps_station_times(self):
    # 사고로 늦은 경의중앙 뒤에서도 Beam 결과의 역별 편차가 FCFS보다 크지 않다.
    services = load_timetable(Path(__file__).parent / "data" / "route_sample_30min.csv", VEHICLES, CONFIG)[:6]
    incidents = [{"event_id": "E1", "kind": "stop", "train_id": services[0].id, "at_position_m": 3000, "duration_s": 120}]
    with tempfile.TemporaryDirectory() as folder:
      totals = {p: run(services, SMALL_BEAM, incidents, folder + "/" + p, p, "quiet")[2] for p in ("fcfs", "beam")}
    self.assertEqual(totals["beam"]["safety_violations"], 0)
    self.assertLessEqual(totals["beam"]["weighted_time_deviation"], totals["fcfs"]["weighted_time_deviation"] + 1e-6)

  def test_beam_runs_on_full_route(self):
    services = [service("G1", dep=100), service("K", "KTX", dep=200, slack=-100, delay=60),
                service("S", "SUIN", dep=900), service("G2", dep=400, loop=True)]
    with tempfile.TemporaryDirectory() as folder:
      world, scheduler, totals = run(services, SMALL_BEAM, [], folder, "beam", "quiet")
      self.assertEqual(totals["completed"], 4)
      self.assertEqual(totals["safety_violations"], 0)
      self.assertTrue(scheduler.history)
      for h in scheduler.history:
        if h["incumbent_cost"] is not None:
          self.assertLessEqual(h["cost"], h["incumbent_cost"] + 1e-5)
      self.assertTrue((Path(folder) / "search.jsonl").exists())

  def test_fcfs_rule_overtake(self):
    # FCFS도 규칙으로 추월한다: 우선순위가 높은 KTX가 경의중앙 뒤에 막히면 경의중앙을 서빙고 대피선에 세운다.
    services = [service("G", dep=100), service("K", "KTX", dep=220, slack=-200)]
    for allow in (True, False):
      with tempfile.TemporaryDirectory() as folder:
        world, scheduler, totals = run(services, replace(CONFIG, allow_overtake=allow), [], folder, "fcfs", "quiet")
      self.assertEqual(totals["safety_violations"], 0)
      self.assertEqual(any(d["kind"] == "overtake" for d in scheduler.deviations), allow)
      self.assertEqual(world.trains["K"].arrived < world.trains["G"].arrived, allow)

  def test_timetable_loop_kept_without_overtake(self):
    # allow_overtake를 꺼도 시간표에 있는 서빙고 대피(sb_loop)는 그대로 지킨다.
    world = World([service("G", loop=True)], replace(CONFIG, allow_overtake=False))
    self.assertTrue(world.trains["G"].service.loop)

  def test_beam_selects_beneficial_dynamic_overtake(self):
    services = [service("G", dep=100), service("K", "KTX", dep=220, slack=-200)]
    config = Config(beam_width=2, departure_window_s=5, min_update_s=15, max_update_s=30,
                    allow_reorder=False, workers=1)
    with tempfile.TemporaryDirectory() as folder:
      world, scheduler, totals = run(services, config, [], folder, "beam", "quiet")
    self.assertTrue(any(d["kind"] == "overtake" for d in scheduler.deviations))
    self.assertEqual(world.entry_sequence, ["G", "K"])
    self.assertLess(world.trains["K"].arrived, world.trains["G"].arrived)
    self.assertEqual(totals["safety_violations"], 0)


class PolicyTests(unittest.TestCase):
  # 피드백 반영분(FCFS = 기본 정책, Beam은 지연 감지 시 재탐색, 무작위 지연 비교)이 전체 구간에서도 성립하는지 본다.
  def test_fcfs_is_default_policy_without_search(self):
    services = [service("A"), service("B", dep=400, delay=60), service("S", "SUIN", dep=500)]
    with tempfile.TemporaryDirectory() as folder:
      world, scheduler, totals = run(services, CONFIG, [], folder, "fcfs", "quiet")
      self.assertEqual((totals["searches"], scheduler.deviations), (0, []))
      self.assertEqual(set(world.modes.values()), {"timetable"})
      self.assertLess(max(abs(t.arrived - t.service.arrival) for t in world.trains.values() if t.id != "B"), 10)

  def test_beam_replans_on_detected_delay(self):
    services = [service("A"), service("B", dep=400, delay=60)]
    with tempfile.TemporaryDirectory() as folder:
      world, scheduler, totals = run(services, SMALL_BEAM, [], folder, "beam", "quiet")
      self.assertTrue(any("DELAY_DETECTED" in h["reasons"] for h in scheduler.history))
      self.assertIn("B", scheduler.delayed)
      self.assertNotIn("A", scheduler.delayed)

  def test_beam_keeps_default_policy_when_nothing_to_gain(self):
    services = [service("A"), service("S", "SUIN", dep=600)]
    with tempfile.TemporaryDirectory() as folder:
      world, scheduler, totals = run(services, SMALL_BEAM, [], folder, "beam", "quiet")
      self.assertEqual(scheduler.deviations, [])
      self.assertEqual(set(world.modes.values()), {"timetable"})

  def test_random_events_inside_each_route(self):
    services = [service("A"), service("S", "SUIN", dep=200), service("K", "KTX", dep=300)]
    for seed in range(20):
      events = random_events(services, CONFIG, seed, 3)
      self.assertEqual(events, random_events(services, CONFIG, seed, 3))
      for e in events:
        if "at_position_m" in e:
          self.assertLess(e["at_position_m"], 2400 if e["train_id"] == "S" else 12700)

  def test_random_comparison_table(self):
    services = [service("A"), service("S", "SUIN", dep=300)]
    with tempfile.TemporaryDirectory() as folder:
      result = random_comparison(services, SMALL_BEAM, [1], 1, folder)
      self.assertEqual(result["seeds"], [1])
      self.assertTrue((Path(folder) / "random_comparison.csv").exists())

  def test_random_departures_are_reproducible_and_truncated(self):
    services = [service("A"), service("K", "KTX", dep=300)]
    sample = random_departure_services(services, CONFIG, 21)
    self.assertEqual(sample, random_departure_services(services, CONFIG, 21))
    self.assertEqual(len(sample), len(services))
    self.assertTrue(all(0 <= s.departure_delay_s <= CONFIG.random_departure_max_s for s in sample))

  def test_random_departure_comparison_reports_overtaking_choice(self):
    services = [service("A"), service("K", "KTX", dep=300)]
    with tempfile.TemporaryDirectory() as folder:
      result = random_departure_comparison(services, SMALL_BEAM, [3], folder)
      self.assertEqual(result["seeds"], [3])
      self.assertEqual(result["trains_per_seed"], 2)
      self.assertTrue((Path(folder) / "random_departure_comparison.csv").exists())


class InputTests(unittest.TestCase):
  def write(self, folder, text):
    path = Path(folder) / "t.csv"
    path.write_text(text, encoding="utf-8-sig")
    return path

  def test_route_columns(self):
    with tempfile.TemporaryDirectory() as folder:
      path = self.write(folder, "train_id,train_type,scheduled_departure,scheduled_arrival,origin,stops,sb_loop,platform\n"
                                "G,경의중앙,08:00,08:22,YS-TERM,IC OS WS,1,CR-3\nE,GYEONGUI,08:05,08:20,,-,,\nK,KTX,08:07,08:20,,,,\n")
      g, e, k = load_timetable(path, VEHICLES, CONFIG)
      self.assertEqual((g.origin, g.stops, g.loop, g.platform, g.lane), ("YS-TERM", ("IC", "OS", "WS"), True, "CR-3", "YS-TERM"))
      self.assertEqual((e.stops, e.origin), ((), None))
      world = World([g, e, k], CONFIG)
      self.assertEqual(world.trains["K"].service.lane, "seoul")
      self.assertEqual(world.paths["E"].stops, ())

  def test_times_column(self):
    with tempfile.TemporaryDirectory() as folder:
      path = self.write(folder, "train_id,train_type,scheduled_departure,scheduled_arrival,times\n"
                                "G,GYEONGUI,08:00,08:22,IC=08:03:30 OS=08:11:00\nK,KTX,08:05,08:20,\n")
      g, k = load_timetable(path, VEHICLES, CONFIG)
      self.assertEqual((g.times, k.times), ((("IC", 29010), ("OS", 29460)), ()))
      for row in ("G,GYEONGUI,08:00,08:22,IC=07:59:00", "G,GYEONGUI,08:00,08:22,ZZ=08:05", "G,GYEONGUI,08:00,08:22,IC08:05"):
        bad = self.write(folder, "train_id,train_type,scheduled_departure,scheduled_arrival,times\n" + row + "\n")
        with self.assertRaises(ValueError):
          load_timetable(bad, VEHICLES, CONFIG)

  def test_bad_route_columns_rejected(self):
    for row in ("G,GYEONGUI,08:00,08:20,YS-XX,,0,,", "G,GYEONGUI,08:00,08:20,,ZZ,0,,", "G,GYEONGUI,08:00,08:20,,,0,CR-9,",
                "G,GYEONGUI,08:00,08:20,,,0,,60", "G,GYEONGUI,08:00,08:20,,,1,,-5"):
      with tempfile.TemporaryDirectory() as folder:
        path = self.write(folder, "train_id,train_type,scheduled_departure,scheduled_arrival,origin,stops,sb_loop,platform,sb_wait_s\n" + row + "\n")
        with self.assertRaises(ValueError):
          load_timetable(path, VEHICLES, CONFIG)
    with tempfile.TemporaryDirectory() as folder:
      path = self.write(folder, "train_id,train_type,scheduled_departure,scheduled_arrival,sb_loop,sb_yield\n"
                                "G,GYEONGUI,08:00,08:20,1,K1 K2\n")
      self.assertEqual(load_timetable(path, VEHICLES, CONFIG)[0].yield_to, ("K1", "K2"))
      path = self.write(folder, "train_id,train_type,scheduled_departure,scheduled_arrival,sb_loop,sb_yield\n"
                                "G,GYEONGUI,08:00,08:20,0,K1\n")
      with self.assertRaises(ValueError):
        load_timetable(path, VEHICLES, CONFIG)


if __name__ == "__main__":
  unittest.main()
