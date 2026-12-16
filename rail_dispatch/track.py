"""용산->청량리 선로 모델: track.json을 읽어 열차 종류별 경로(점유 자원 목록)를 만든다.

경로는 시작점부터 순서대로 놓인 Segment 목록이다. 같은 id를 쓰는 경로끼리는 그 선로를 함께 쓰고,
서로 다른 id라도 conflicts에 있으면 동시에 쓸 수 없다(분기기 진로 충돌).
역 위치는 승강장 끝(열차 앞머리 정지 위치)이다. 갈라지는 역(용산·서빙고·왕십리·청량리)에서는
역 앞에 승강장·분기 구간을, 역 뒤에 합류 구간을 두고 그만큼 이웃 폐색 구간을 줄인다.
"""
import bisect
import json
from dataclasses import dataclass, field
from pathlib import Path

TRACK_FILE = Path(__file__).resolve().parent.parent / "track.json"


@dataclass(frozen=True)
class Segment:
  id: str
  length_m: float
  kind: str  # 종류: approach(외부 접근), platform(승강장), track, junction(분기), block(폐색), exit(출구)


@dataclass
class Route:
  segments: list
  stops: dict  # 역 코드 -> 경로 시작에서 정지 위치까지 거리(m)
  starts: list = field(init=False)  # Segment별 시작 위치, 마지막 값은 경로 끝
  ids: list = field(init=False)  # Segment id 목록(구간 조회 때 잘라 쓴다)

  def __post_init__(self):
    self.ids = [segment.id for segment in self.segments]
    self.starts = [0.0]
    for segment in self.segments:
      self.starts.append(self.starts[-1] + segment.length_m)

  @property
  def length_m(self):
    return self.starts[-1]

  def index(self, x):
    # 위치 x(m)를 포함하는 Segment 번호다. 경로 밖은 처음·마지막 Segment로 붙인다.
    return min(max(bisect.bisect_right(self.starts, x) - 1, 0), len(self.segments) - 1)


def load_track(path=TRACK_FILE):
  with open(path, encoding="utf-8-sig") as stream:
    return json.load(stream)


def conflict_map(track):
  # 진로 충돌 쌍을 양방향 사전으로 바꾼다.
  result = {}
  for a, b in track["conflicts"]:
    result.setdefault(a, set()).add(b)
    result.setdefault(b, set()).add(a)
  return result


def end_code(track, platform):
  # 경로가 끝나는 정지 위치의 이름이다. 왕십리 반복선이면 그 선로, 아니면 청량리다.
  return platform if platform in track["turnbacks"] else track["terminal"]["station"]


def terminal_platform(track, kind):
  # 청량리 도착 승강장은 열차 객체가 아니라 track.json의 종류별 배정으로 정한다.
  for name, platform in track["terminal"]["platforms"].items():
    if kind in platform["kinds"]:
      return name
  raise ValueError(f"No Cheongnyangni platform for {kind}")


def service_defaults(track, kind):
  # 종류별 출발 선로·접근 선로·중간 정차역·정차시간 기본값이다.
  return dict(track["services"][kind])


def station_zone(track, code, kind, origin, approach, loop, platform, ws_loop=False):
  # 역 앞(before)과 뒤(after)에 놓이는 선로 Segment다. 일반 역은 본선 폐색 위의 한 점이다.
  P, J = track["platform_length_m"], track["junction_length_m"]
  if code == "YS":
    before = [Segment(origin, P, "platform" if track["origins"][origin]["platform"] else "track")]
    if approach:
      length = track["approaches"][approach]["length_m"]
      if length is None:
        raise ValueError(f"Approach length unknown: {approach}")
      before[:0] = blocks(approach, "A", length, track["block_length_m"], "approach")
    return before, [Segment(track["origins"][origin]["junction"], J, "junction")]
  if code in track["loops"] and origin != track["merges"].get(code, {}).get("branch"):
    use_loop = ws_loop if code == "WS" else loop
    passing = track["loops"][code]
    side = passing["loop"] if use_loop else passing["main"]
    return [Segment(passing["entry"], J, "junction"), Segment(side, P, "platform")], [Segment(passing["exit"], J, "junction")]
  if code in track["merges"]:
    ws = track["merges"][code]
    if origin != ws["branch"]:
      return [Segment(ws["main"], P, "platform")], [Segment(ws["main_junction"], J, "junction")]
    # 수인분당 승강장 -> 연결선 -> 본선 합류. 반복선으로 가는 열차는 build_route가 뒤를 붙인다.
    link = [Segment(ws["link"], J, "track"), Segment(ws["branch_junction"], J, "junction")]
    after = [] if platform in track["turnbacks"] else link
    return [Segment(ws["branch"], P, "platform")], after
  if code == track["terminal"]["station"]:
    info = track["terminal"]["platforms"][platform]
    through = kind in track["terminal"]["through"]
    after = [Segment("CR-EXIT", track["terminal"]["exit_length_m"], "exit")] if through else []
    link = [Segment(info["link"], J, "junction")] if "link" in info else []
    stop = Segment(platform, info.get("length_m", P), "platform")
    return [Segment(info["junction"], J, "junction"), *link, stop], after
  if code in track["platforms"]:
    return [Segment(track["platforms"][code], P, "platform")], []
  return [], []


def build_route(track, kind, origin="YS-GJ-DN", approach=None, loop=False, platform=None, ws_loop=False):
  """열차 종류의 용산(수인분당 승강장에서 출발하면 왕십리)->청량리 경로를 만든다.

  origin: 출발 선로(YS-GJ-DN, YS-TERM, YS-KTX, WS-BD-3), approach: 그 앞 외부 접근 선로(seoul 등),
  loop: 서빙고 대피선 사용 여부, ws_loop: 왕십리 대피선 사용 여부, platform: 청량리 승강장(없으면 종류별 기본 배정) 또는 왕십리 반복선.
  """
  platform = platform or terminal_platform(track, kind)
  turnback = track["turnbacks"].get(platform)
  codes = list(track["stations"])
  for code, merge in track["merges"].items():
    if origin == merge["branch"]:
      codes = codes[codes.index(code):]
  if turnback:
    codes = [turnback["station"]]
  zones = {c: station_zone(track, c, kind, origin, approach, loop, platform, ws_loop) for c in codes}
  km = {c: track["stations"][c][1] * 1000 for c in codes}
  segments, stops, x = [], {}, 0.0
  for i, code in enumerate(codes):
    before, after = zones[code]
    segments += before
    x += sum(s.length_m for s in before)
    stops[code] = x
    segments += after
    x += sum(s.length_m for s in after)
    if i + 1 < len(codes):
      nxt = codes[i + 1]
      start = km[code] + sum(s.length_m for s in after)
      end = km[nxt] - sum(s.length_m for s in zones[nxt][0])
      for block in blocks(code, nxt, end - start, track["block_length_m"]):
        segments.append(block)
        x += block.length_m
  if turnback:
    segments += [Segment(turnback["junction"], track["junction_length_m"], "junction"),
                 Segment(platform, track["platform_length_m"], "track")]
    stops[platform] = x + track["junction_length_m"] + track["platform_length_m"]
  return Route(segments, stops)


def blocks(a, b, length, size, kind="block"):
  # 역 사이 본선을 size(m) 폐색으로 나누고 남는 길이는 마지막 폐색에 둔다.
  count, rest = int(length // size), length % size
  sizes = [size] * count + ([rest] if rest > 1e-6 else [])
  return [Segment(f"{a}>{b}:B{i + 1:02d}", s, kind) for i, s in enumerate(sizes)]
