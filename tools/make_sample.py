"""합성 용산->청량리 첨두 시간표(실측 아님)를 만든다. 테스트 입력(tests/data/route_sample_*min.csv)이다.

실행: python -m tools.make_sample 30 (저장소 루트에서, 숫자는 시간표 길이(분))

예정 도착 = 출발 + 45 km/h 추정 주행시간 + 30 s 이다. 역별 시각(times)은 출발~도착 시간을
45 km/h 최단 주행시간 비율로 나눠 정한다. 정차역은 출발, 통과역은 통과 시각이다.
경의중앙 6분, 수인분당(왕십리) 5분 간격, KTX 2편·ITX 1편이다. KTX 바로 앞 경의중앙은 서빙고 대피선에서
WAIT초 더 기다려 KTX를 먼저 보낸다.
"""
import csv
import sys
from pathlib import Path

from rail_dispatch.config import Config, VEHICLES
from rail_dispatch.io import Service, clock
from rail_dispatch.physics import World

START, WAIT = 7 * 3600, 180  # 07:00 시작, 대피선 추가 대기(s)


def planned(kind, dep, **route):
  # 열차 한 편의 예정 도착 시각과 역별 시각 문자열이다.
  draft = Service("X", kind, dep, dep + 1e6, VEHICLES[kind], **route)
  world = World([draft], Config())
  train, path = world.trains["X"], world.paths["X"]
  arr = dep + round(world.remaining_estimate(train, 45, entry=True)) + 30
  whole = world.minimum_time(train, 45, entry=True)
  times = []
  for code, x in path.route.stops.items():
    x -= path.offset
    if 0 < x < path.arrival_x:
      share = world.minimum_time(train, 45, x, entry=True) / whole
      times.append(f"{code}={clock(dep + round((arr - dep) * share))}")
  return arr, " ".join(times)


def main(minutes):
  end = START + minutes * 60
  rows = []
  ktx = {START + 8 * 60 + 90, START + 26 * 60 + 90}
  for k, dep in enumerate(range(START, end, 360)):
    loop = any(0 < t - dep < 360 for t in ktx)
    kind, origin = ("ITX", "YS-TERM") if k == 2 else ("GYEONGUI", "YS-GJ-DN")
    wait = WAIT if loop else 0
    arr, times = planned(kind, dep, origin=origin, loop=loop, loop_wait_s=wait)
    rows.append((f"G{k:02d}", kind, dep, arr, times, origin, int(loop), wait))
  for k, dep in enumerate(t for t in sorted(ktx) if t < end):
    rows.append((f"K{k:02d}", "KTX", dep, *planned("KTX", dep), "YS-KTX", 0, 0))
  for k, dep in enumerate(range(START + 60, end, 300)):
    rows.append((f"S{k:02d}", "SUIN", dep, *planned("SUIN", dep, origin="WS-BD-3"), "WS-BD-3", 0, 0))
  out = Path(__file__).resolve().parents[1] / "tests" / "data" / f"route_sample_{minutes}min.csv"
  with out.open("w", encoding="utf-8-sig", newline="") as stream:
    writer = csv.writer(stream)
    writer.writerow(["train_id", "train_type", "scheduled_departure", "scheduled_arrival",
                     "origin", "sb_loop", "sb_wait_s", "times"])
    for ident, kind, dep, arr, times, origin, loop, wait in sorted(rows, key=lambda r: r[2]):
      writer.writerow([ident, kind, clock(dep), clock(arr), origin, loop, wait, times])
  print(out, len(rows))


if __name__ == "__main__":
  main(int(sys.argv[1]) if len(sys.argv) > 1 else 30)
