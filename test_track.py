import unittest

import target  # noqa: F401  구현 폴더를 import 경로에 넣는다
try:
  from rail_dispatch.track import load_track, build_route, conflict_map
except ImportError:  # 선로 모델이 없는 구현 폴더(PBL2_feedback)
  load_track = None


def ids(route):
  return [s.id for s in route.segments]


@unittest.skipIf(load_track is None, "rail_dispatch.track 없음")
class TrackTests(unittest.TestCase):
  def setUp(self):
    self.track = load_track()

  def test_yongsan_to_cheongnyangni_distance(self):
    for kind, origin in (("GYEONGUI", "YS-GJ-DN"), ("ITX", "YS-TERM"), ("KTX", "YS-KTX")):
      route = build_route(self.track, kind, origin)
      self.assertAlmostEqual(route.stops["CR"] - route.stops["YS"], 12700)
      self.assertAlmostEqual(route.stops["WS"] - route.stops["YS"], 10300)

  def test_seobinggo_loop_differs_only_at_platform(self):
    main = ids(build_route(self.track, "GYEONGUI"))
    loop = ids(build_route(self.track, "GYEONGUI", loop=True))
    self.assertEqual([a for a, b in zip(main, loop) if a != b], ["SB-DN-MAIN"])
    self.assertIn("SB-DN-LOOP", loop)
    self.assertIn("J_SB:DN_ENTRY", main)

  def test_suin_merges_at_wangsimni(self):
    suin = build_route(self.track, "SUIN", "WS-BD-3")
    main = build_route(self.track, "GYEONGUI")
    self.assertEqual(suin.segments[0].id, "WS-BD-3")
    shared = set(ids(suin)) & set(ids(main))
    self.assertTrue(shared and all(s.startswith("WS>CR:") for s in shared))
    self.assertIn("J_WS:GJ>DN", conflict_map(self.track)["J_WS:L>DN"])

  def test_cheongnyangni_platforms_from_config(self):
    self.assertEqual(build_route(self.track, "KTX", "YS-KTX").segments[-1].id, "CR-3")
    self.assertEqual(build_route(self.track, "ITX", "YS-TERM").segments[-1].id, "CR-4")
    self.assertEqual(build_route(self.track, "SUIN", "WS-BD-3").segments[-1].id, "CR-BD")
    freight = build_route(self.track, "FREIGHT", "YS-KTX")
    self.assertEqual(ids(freight)[-2:], ["CR-3", "CR-EXIT"])
    self.assertEqual(build_route(self.track, "GYEONGUI", platform="CR-3").segments[-1].id, "CR-3")

  def test_ktx_observed_from_seoul(self):
    route = build_route(self.track, "KTX", "YS-KTX", approach="seoul")
    self.assertEqual(route.segments[0].id, "seoul>A:B01")
    self.assertEqual({s.kind for s in route.segments[:16]}, {"approach"})
    self.assertAlmostEqual(route.stops["YS"], 3400)
    with self.assertRaises(ValueError):
      build_route(self.track, "FREIGHT", "YS-KTX", approach="susaek")

  def test_segment_lookup(self):
    route = build_route(self.track, "GYEONGUI")
    self.assertEqual(route.segments[route.index(route.stops["SB"] - 1)].id, "SB-DN-MAIN")
    self.assertEqual(route.segments[route.index(route.length_m)].id, "CR-4")


if __name__ == "__main__":
  unittest.main()
