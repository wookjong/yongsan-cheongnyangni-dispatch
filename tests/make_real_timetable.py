"""코레일 공식 시각표(평일)에서 용산->청량리 하행 모델 입력 CSV를 만든다.

입력: 과제연구/rail_observation/report/용산청량리_열차시간표_20261202.xlsx (저장소 밖 로컬 자료. 저장소와 같은 폴더의 상위 26-2/과제연구에 있다고 본다) (평일_용산→청량리, 수인분당_왕십리청량리 시트)
- 경의중앙·ITX-청춘: 용산 출발과 청량리 도착이 있는 열차. 역에 도착 시각이 있으면 정차, 없으면 통과다.
- KTX: 코레일 시각표에는 용산~왕십리 시각이 없다(통과). 레일.블루(rail.blue) 운행시각표를 사용자가 직접 조회한 값
  (data/ktx_railblue_20261214.csv, 15초 단위, 통과 시각은 사이트 자체 제작일 수 있음)으로 용산~왕십리 통과와 청량리 도착을 둔다.
  18편 모두 조회했다(821만 이촌~응봉이 느림). 파일에 없는 편은 공통 소요 시간(RAILBLUE_OFFSETS)을 쓴다.
  금토일 운행 열차와 청량리 출발 열차는 뺀다. 시각이 같은 두 편(KTX-이음 병결 운행, 예: 705·807)은 길이 2배인 한 열차로 합친다.
- 수인분당: 청량리까지 가는 열차만(왕십리 출발 -> 청량리 도착).
- 서빙고: 경의중앙이 서 있는 동안(도착~출발) 다른 열차가 서빙고를 지나가면 대피선(sb_loop=1)에서 그 열차(sb_yield)를
  먼저 보낸다고 본다. 대피선 대기(sb_wait_s)는 서빙고 정차시간에서 보통 정차시간을 뺀 값이다.
- ITX-청춘 회송(D2006, D2036): 레일.블루 조회값(data/itx_deadhead_railblue_20261214.csv). 용산 출발, 모든 역과 청량리 통과.
- 화물(3223, 3331, 3227): 공공데이터포털 화물열차 운행시간표(15042241, 2025.4.)의 용산~청량리 계획
  (data/freight_plan_20261214.csv). NXLogis 2026-12-14 계획이 같다. 용산 통과, 중간역 통과, 청량리 도착(승무원 교대).
"""
import csv
from datetime import time
from pathlib import Path

import openpyxl

import target  # noqa: F401
from rail_dispatch.config import VEHICLES
from rail_dispatch.io import clock, seconds
from rail_dispatch.track import load_track

RAILBLUE = Path(__file__).parent / "data" / "ktx_railblue_20261214.csv"
DEADHEAD = Path(__file__).parent / "data" / "itx_deadhead_railblue_20261214.csv"
FREIGHT = Path(__file__).parent / "data" / "freight_plan_20261214.csv"
# 레일.블루 KTX-이음 서울 출발 기준 소요 시간(초): 용산~왕십리 통과, 청량리 도착(821 외 17편 공통)
RAILBLUE_OFFSETS = {"YS": 330, "IC": 495, "SB": 570, "HN": 690, "OS": 765, "EB": 870, "WS": 960, "CR": 1140}
SOURCE = Path(__file__).resolve().parents[3] / "과제연구" / "rail_observation" / "report" / "용산청량리_열차시간표_20261202.xlsx"
CODES = ["YS", "IC", "SB", "HN", "OS", "EB", "WS", "CR"]  # 시트 열 순서(역마다 도착, 출발/통과)
KINDS = {"경의중앙": "GYEONGUI", "ITX-청춘": "ITX", "KTX": "KTX"}


def sec(value):
  # 새벽 3시 전은 전날 운행의 연장이라 24시 뒤로 둔다(자정을 넘는 열차).
  return None if value is None else (value.hour + 24 * (value.hour < 3)) * 3600 + value.minute * 60 + value.second


def ktx_times(seoul):
  # KTX 열차번호 -> 역 코드별 시각(초). 조회한 편은 그 값, 아니면 서울 출발 + 레일.블루 소요 시간이다.
  with RAILBLUE.open(encoding="utf-8-sig") as stream:
    rows = {r["train"]: {c: sec(time.fromisoformat(r[c if c != "CR" else "CR_arr"])) for c in RAILBLUE_OFFSETS}
            for r in csv.DictReader(stream)}
  return lambda ident: rows.get(ident) or {c: seoul[ident] + s for c, s in RAILBLUE_OFFSETS.items()}


def main_line(sheet):
  rows, seoul = [], {}
  lines = list(sheet.iter_rows(min_row=4, values_only=True))
  for r in lines:
    if r[0] == "KTX" and "서울 " in (r[21] or ""):
      seoul[str(r[1])] = sec(time.fromisoformat(r[21].split("서울 ")[1].split(" 출발")[0]))
  ktx = ktx_times(seoul)
  for r in lines:
    kind, ident, days, note = KINDS.get(r[0]), str(r[1]), r[4], r[21] or ""
    arr = {c: sec(r[5 + 2 * i]) for i, c in enumerate(CODES)}
    dep = {c: sec(r[6 + 2 * i]) for i, c in enumerate(CODES)}
    if kind == "KTX":
      if r[2] == "청량리" or days == "금토일":
        continue
      t = ktx(ident)
      rows.append(dict(train_id=f"KTX{ident}", train_type="KTX", scheduled_departure=t["YS"], scheduled_arrival=t["CR"],
                       origin="YS-KTX", stops=[], times={c: t[c] for c in CODES[1:-1]}))
      continue
    if kind is None or dep["YS"] is None or arr["CR"] is None:
      continue
    mid = CODES[1:-1]
    stops = [c for c in mid if arr[c] is not None]
    rows.append(dict(train_id=ident, train_type=kind, scheduled_departure=dep["YS"], scheduled_arrival=arr["CR"],
                     origin="YS-TERM" if kind == "ITX" else "YS-GJ-DN", stops=stops,
                     times={c: dep[c] for c in mid if dep[c] is not None}, sb=(arr["SB"], dep["SB"])))
  return rows


def sb_loops(rows):
  # 경의중앙이 서빙고에 서 있는 동안 서빙고를 지나가는 열차가 있으면 대피선에서 그 열차를 먼저 보낸다(합친 KTX 이름으로).
  dwell = load_track()["services"]["GYEONGUI"]["dwell_s"]
  passing = [(r["times"]["SB"], r["train_id"]) for r in rows if "SB" not in r["stops"] and "SB" in r["times"]]
  for row in rows:
    arr, dep = row.get("sb", (None, None))
    if row["train_type"] == "GYEONGUI" and arr is not None:
      row["yield"] = [ident for at, ident in passing if arr <= at <= dep]
      row["wait"] = max(0, dep - arr - dwell) if row["yield"] else 0
  return rows


def couple(rows):
  # 서울 출발·청량리 시각이 같은 KTX 두 편은 붙여 달리는 한 열차다.
  merged, seen = [], {}
  for row in rows:
    key = (row["train_type"], row["scheduled_departure"], row["scheduled_arrival"])
    if row["train_type"] == "KTX" and key in seen:
      first = seen[key]
      first["train_id"] += "+" + row["train_id"].removeprefix("KTX")
      first["length_m"] = 2 * VEHICLES["KTX"].length_m
      continue
    seen[key] = row
    merged.append(row)
  return merged


def suin(sheet):
  rows = []
  for r in sheet.iter_rows(min_row=3, values_only=True):
    if r[0] == "평일" and r[7] is not None and r[6] is not None:
      rows.append(dict(train_id=r[2], train_type="SUIN", scheduled_departure=sec(r[6]), scheduled_arrival=sec(r[7]),
                       origin="WS-BD-3", stops=[], times={}))
  return rows


def passing(path, kind, origin):
  # 용산 출발·통과, 중간역 통과, 청량리 시각이 있는 파일(회송, 화물)이다.
  with path.open(encoding="utf-8-sig") as stream:
    return [dict(train_id=r["train"], train_type=kind, scheduled_departure=seconds(r["YS"]), scheduled_arrival=seconds(r["CR"]),
                 origin=origin, stops=[], times={c: seconds(r[c]) for c in CODES[1:-1]}) for r in csv.DictReader(stream)]


def deadhead():
  # ITX-청춘 회송: 용산 출발, 청량리 통과(scheduled_arrival = 청량리 통과 시각)다.
  return passing(DEADHEAD, "ITX_DEAD", "YS-TERM")


def freight():
  # 화물: 서울역에서 와 용산을 지나고 청량리에 선다(scheduled_arrival = 청량리 도착).
  return passing(FREIGHT, "FREIGHT", "YS-KTX")


def main():
  book = openpyxl.load_workbook(SOURCE, read_only=True, data_only=True)
  rows = sb_loops(couple(main_line(book["평일_용산→청량리"])) + deadhead() + freight() + suin(book["수인분당_왕십리청량리"]))
  rows.sort(key=lambda r: (r["scheduled_departure"], r["train_id"]))
  out = Path(__file__).parent / "data" / "real_weekday_dn.csv"
  with out.open("w", encoding="utf-8-sig", newline="") as stream:
    writer = csv.writer(stream)
    writer.writerow(["train_id", "train_type", "scheduled_departure", "scheduled_arrival", "origin", "stops", "sb_loop", "sb_wait_s", "sb_yield", "times", "length_m"])
    for r in rows:
      writer.writerow([r["train_id"], r["train_type"], clock(r["scheduled_departure"]), clock(r["scheduled_arrival"]),
                       r["origin"], " ".join(r["stops"]) or "-", int(bool(r.get("yield"))), r.get("wait") or "", " ".join(r.get("yield", [])),
                       " ".join(f"{c}={clock(t)}" for c, t in r["times"].items()), r.get("length_m", "")])
  print(out, len(rows))


if __name__ == "__main__":
  main()
