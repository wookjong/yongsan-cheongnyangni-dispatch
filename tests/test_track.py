"""선로 모델(track.json -> 열차 종류별 경로) 테스트."""
import unittest

from rail_dispatch.track import load_track, build_route, conflict_map


def ids(route):
  return [s.id for s in route.segments]


class TrackTests(unittest.TestCase):
  def setUp(self):
    self.track = load_track()

  def test_yongsan_to_cheongnyangni_distance(self):
    for kind, origin in (("GYEONGUI", "YS-GJ-DN"), ("ITX", "YS-TERM"), ("KTX", "YS-KTX")):
      route = build_route(self.track, kind, origin)
      self.assertAlmostEqual(route.stops["CR"] - route.stops["YS"], 12700)
      self.assertAlmostEqual(route.stops["WS"] - route.stops["YS"], 10300)

  def test_wangsimni_loop_preserves_merge_and_branch(self):
    main = build_route(self.track, "GYEONGUI")
    side = build_route(self.track, "GYEONGUI", ws_loop=True)
    self.assertEqual(main.stops, side.stops)
    self.assertEqual(set(ids(side)) - set(ids(main)), {"WS-DN-LOOP"})
    self.assertEqual(set(ids(main)) - set(ids(side)), {"WS-GJ-DN"})
    self.assertIn("J_WS:GJ>DN", ids(side))
    for platform in (None, "WS-TB1", "WS-TB2"):
      route = build_route(self.track, "SUIN", "WS-BD-3", platform=platform, ws_loop=True)
      self.assertEqual(ids(route)[0], "WS-BD-3")
      self.assertNotIn("WS-DN-LOOP", ids(route))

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
    self.assertEqual(build_route(self.track, "FREIGHT", "YS-KTX").segments[-1].id, "CR-3")
    self.assertEqual(ids(build_route(self.track, "ITX_DEAD", "YS-TERM"))[-2:], ["CR-3", "CR-EXIT"])
    self.assertEqual(build_route(self.track, "GYEONGUI", platform="CR-3").segments[-1].id, "CR-3")

  def test_ktx_observed_from_seoul(self):
    route = build_route(self.track, "KTX", "YS-KTX", approach="seoul")
    self.assertEqual(route.segments[0].id, "seoul>A:B01")
    self.assertEqual({s.kind for s in route.segments[:16]}, {"approach"})
    self.assertAlmostEqual(route.stops["YS"], 3400)

  def test_segment_lookup(self):
    route = build_route(self.track, "GYEONGUI")
    self.assertEqual(route.segments[route.index(route.stops["SB"] - 1)].id, "SB-DN-MAIN")
    self.assertEqual(route.segments[route.index(route.length_m)].id, "CR-4")


if __name__ == "__main__":
  unittest.main()
