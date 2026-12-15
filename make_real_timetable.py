"""코레일 공식 시각표(평일)에서 용산->청량리 하행 모델 입력 CSV를 만든다.

입력: 과제연구/rail_observation/report/용산청량리_열차시간표_20261202.xlsx (평일_용산→청량리, 수인분당_왕십리청량리 시트)
- 경의중앙·ITX-청춘: 용산 출발과 청량리 도착이 있는 열차. 역에 도착 시각이 있으면 정차, 없으면 통과다.
- KTX: 시각표에 용산~왕십리 시각이 없다(통과). 서울 출발에서 모델의 서울역 접근 주행시간을 더해 용산 통과 시각으로 둔다(가정).
  청량리 시각은 출발이라(강릉행) 모델의 KTX 청량리 정차시간(track.json, 120 s)을 빼 도착으로 둔다(가정).
  금토일 운행 열차와 청량리 출발 열차는 뺀다. 시각이 같은 두 편(KTX-이음 병결 운행, 예: 705·807)은 길이 2배인 한 열차로 합친다.
- 수인분당: 청량리까지 가는 열차만(왕십리 출발 -> 청량리 도착).
- 서빙고: 경의중앙이 서 있는 동안 다른 열차가 서빙고를 지나가면 대피선(sb_loop=1)을 쓴다고 본다.
  KTX의 서빙고 통과 시각은 용산 통과~청량리 도착을 거리 비율로 나눠 이 판정에만 쓴다.
- 화물은 2025 계획 기록뿐이라(2026 유효성 미확인) 넣지 않는다.
"""
import csv
from datetime import time
from pathlib import Path

import openpyxl

import target  # noqa: F401
from rail_dispatch.config import Config, VEHICLES
from rail_dispatch.io import Service, clock
from rail_dispatch.physics import World
from rail_dispatch.track import load_track

SOURCE = Path(__file__).resolve().parents[2] / "과제연구" / "rail_observation" / "report" / "용산청량리_열차시간표_20261202.xlsx"
CODES = ["YS", "IC", "SB", "HN", "OS", "EB", "WS", "CR"]  # 시트 열 순서(역마다 도착, 출발/통과)
KINDS = {"경의중앙": "GYEONGUI", "ITX-청춘": "ITX", "KTX": "KTX"}


def sec(value):
  # 새벽 3시 전은 전날 운행의 연장이라 24시 뒤로 둔다(자정을 넘는 열차).
  return None if value is None else (value.hour + 24 * (value.hour < 3)) * 3600 + value.minute * 60 + value.second


def ktx_approach_s():
  # 서울역 정지 출발 -> 용산 통과까지 모델이 쓰는 접근 주행시간이다(World의 출현 시각 계산과 같다).
  world = World([Service("K", "KTX", 0, 10 ** 6, VEHICLES["KTX"])], Config())
  train = world.trains["K"]
  return train.ready - train.spawn_at


def main_line(sheet):
  rows, approach = [], ktx_approach_s()
  track = load_track()
  km = {c: track["stations"][c][1] for c in CODES}
  dwell = track["services"]["KTX"]["terminal_dwell_s"]
  for r in sheet.iter_rows(min_row=4, values_only=True):
    kind, ident, days, note = KINDS.get(r[0]), str(r[1]), r[4], r[21] or ""
    arr = {c: sec(r[5 + 2 * i]) for i, c in enumerate(CODES)}
    dep = {c: sec(r[6 + 2 * i]) for i, c in enumerate(CODES)}
    if kind == "KTX":
      if r[2] == "청량리" or days == "금토일":
        continue
      seoul = sec(time.fromisoformat(note.split("서울 ")[1].split(" 출발")[0]))
      ys, cr = round(seoul + approach), dep["CR"] - dwell
      sb = ys + (cr - ys) * (km["SB"] - km["YS"]) / (km["CR"] - km["YS"])
      rows.append(dict(train_id=f"KTX{ident}", train_type="KTX", scheduled_departure=ys,
                       scheduled_arrival=cr, origin="YS-KTX", stops=[], times={}, sb_pass=sb))
      continue
    if kind is None or dep["YS"] is None or arr["CR"] is None:
      continue
    mid = CODES[1:-1]
    stops = [c for c in mid if arr[c] is not None]
    rows.append(dict(train_id=ident, train_type=kind, scheduled_departure=dep["YS"], scheduled_arrival=arr["CR"],
                     origin="YS-TERM" if kind == "ITX" else "YS-GJ-DN", stops=stops,
                     times={c: dep[c] for c in mid if dep[c] is not None}, sb=(arr["SB"], dep["SB"])))
  # 경의중앙이 서빙고에 서 있는 동안(도착~출발) 다른 열차가 서빙고를 지나가면 대피선을 쓴다.
  passing = [r.get("sb_pass", r["times"].get("SB")) for r in rows if "SB" not in r["stops"]]
  for row in rows:
    if row["train_type"] == "GYEONGUI" and row["sb"][0] is not None:
      row["loop"] = any(t is not None and row["sb"][0] <= t <= row["sb"][1] for t in passing)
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


def main():
  book = openpyxl.load_workbook(SOURCE, read_only=True, data_only=True)
  rows = couple(main_line(book["평일_용산→청량리"])) + suin(book["수인분당_왕십리청량리"])
  rows.sort(key=lambda r: (r["scheduled_departure"], r["train_id"]))
  out = Path(__file__).parent / "data" / "real_weekday_dn.csv"
  with out.open("w", encoding="utf-8-sig", newline="") as stream:
    writer = csv.writer(stream)
    writer.writerow(["train_id", "train_type", "scheduled_departure", "scheduled_arrival", "origin", "stops", "sb_loop", "times", "length_m"])
    for r in rows:
      writer.writerow([r["train_id"], r["train_type"], clock(r["scheduled_departure"]), clock(r["scheduled_arrival"]),
                       r["origin"], " ".join(r["stops"]) or "-", int(r.get("loop", False)),
                       " ".join(f"{c}={clock(t)}" for c, t in r["times"].items()), r.get("length_m", "")])
  print(out, len(rows))


if __name__ == "__main__":
  main()
