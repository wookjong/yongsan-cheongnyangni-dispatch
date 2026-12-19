from dataclasses import dataclass, fields
import json
import math


def effective_weight(base_weight, lateness_s, scale_s):
  return base_weight * (1 + (max(0.0, lateness_s) / scale_s) ** 2)


@dataclass(frozen=True)
class Vehicle:
  length_m: float
  max_speed_kmh: float
  acceleration_mps2: float
  braking_mps2: float


VEHICLES = {
  "GYEONGUI": Vehicle(160.0, 110.0, 3.0 / 3.6, 3.5 / 3.6),
  "SUIN": Vehicle(120.0, 110.0, 3.0 / 3.6, 3.5 / 3.6),
  "KTX": Vehicle(150.5, 260.0, 2.0 / 3.6, 2.7 / 3.6),
  "ITX": Vehicle(162.0, 180.0, 2.0 / 3.6, 3.0 / 3.6),
  "FREIGHT": Vehicle(400.0, 70.0, 1.0 / 3.6, 1.5 / 3.6),  # 가정값(실제 편성 길이·성능 미확인)
  "ITX_DEAD": Vehicle(162.0, 180.0, 2.0 / 3.6, 3.0 / 3.6),  # ITX-청춘 회송(손님 없이 평내기지·망우로, 청량리 통과)
}


@dataclass(frozen=True)
class Config:
  route_length_m: float = 12700.0 #용산 - 청량리 12.7 km (평가 구간, 장애 위치 범위). 실제 선로는 track.json
  block_length_m: float = 200.0 #폐색구간 200m (Look-ahead 거리 여유에만 쓴다. 폐색 자체는 track.json)
  track_file: str = "" #선로 모델 파일, 비우면 저장소의 track.json
  base_speed_kmh: float = 45.0 #기준 속도 (통과 열차 접근속도, 미진입 열차 도착 추정, base 정책, recover 시작)
  line_speed_kmh: float = 90.0 #선로 최고속도 (공개 자료의 용산~청량리 상한, 실측 아님). Beam recover 상한
  #기본 속도 정책은 시간표 추종이다. 예정 도착보다 이 시간만큼 앞을 목표로 남은 구간 속도를 매 단계 다시 계산한다.
  schedule_margin_s: float = 0.0
  schedule_min_speed_kmh: float = 20.0 #시간표보다 앞설 때도 이 속도 아래로는 늦추지 않는다
  #늦은 열차의 기본 회복 상한: max(이 값, 지금 시간표 구간의 시간표 순항속도).
  #속도 실측값이 아니라 왕십리~청량리 모델을 12/07-12/11 지연에 맞춘 값이다(MAE 34.5 s). observed_recovery를 켜면 쓰지 않는다.
  recovery_speed_kmh: float = 45.0
  #정지거리 = 반응시간*주행속도 + 열차 정지거리 + 추가 안전거리
  reaction_s: float = 1.0 #반응시간
  safety_margin_m: float = 10.0 #추가 안전거리
  dt_s: float = 1.0
  lookahead_s: float = 300.0 #Look-ahead 관찰 시간
  beam_width: int = 3
  workers: int = 4 #Beam 후보를 동시에 평가할 프로세스 수(1이면 직렬, 결과는 같다)
  departure_step_s: int = 5
  departure_window_s: int = 20
  #화물은 우선순위가 가장 낮아 실제로는 몇 분씩 늦게 보내기도 한다. Beam은 화물에 따로 긴 출발 후보를 준다.
  freight_departure_offsets_s: tuple = (0, 60, 180, 300, 600, 900)  #화물 출발 후보(초 뒤). 많으면 탐색이 크게 느려진다
  freight_departure_window_s: int = 900  #화물 순서 변경 범위와 예측 시간 연장
  reorder_window_s: float = 120.0
  allow_reorder: bool = True
  max_update_s: float = 30.0
  min_update_s: float = 15.0
  recovery_full_delay_s: float = 60.0
  delay_trigger_s: float = 10.0 #예측 도착 지연이 이 값을 넘으면 Beam 재탐색(DELAY_DETECTED)
  entry_weight: float = 1.0
  arrival_weight: float = 1.0
  station_weight: float = 1.0  # 역별 시간표 시각(times) 편차 가중치. 역마다 |실제-예정|에 곱한다
  quadratic_weight_scale_s: float = 60.0  #늦을수록 가중치를 키운다: w(1 + (지연/60 s)^2)
  allow_overtake: bool = True  #운행 중 대피선 추월(FCFS는 우선순위 규칙, Beam은 예측으로 판단). 시간표의 대피는 늘 지킨다
  allow_ws_overtake: bool = True  #왕십리 대피선도 운행 중 추월에 쓴다
  overtake_wait_cap_s: float = 1800.0  #대피선 추가 대기 상한
  overtake_lookahead_s: float = 1800.0  #추월 후보를 비교하는 긴 예측 시간
  random_departure_mean_s: float = 161.4  #random-departure-compare의 출발 지연 분포(절단 정규분포)
  random_departure_std_s: float = 31.9
  random_departure_max_s: float = 1800.0
  #실측 반영 스위치. 실제 운행에서 본 보정(observed_*)은 기본으로 켠다.
  #observed_recovery: 늦어도 역 사이를 시간표 속도보다 빨리 달리지 않는다(FCFS·Beam 모두, recovery_speed_kmh 하한 없음).
  #  실측 7일: 용산 지연 60 s 이상 열차의 역간 주행시간 중앙값이 시간표와 -4~+4 s 차이다.
  #beam_line_speed: observed_recovery를 켠 채 Beam의 recover·follow만 line_speed_kmh까지 허용한다(관제가 회복 운전을 지시하는 가정).
  #  기본으로 켠다. FCFS는 시간표 속도를 지키고(실측과 같음), Beam만 늦은 열차를 가속시킬 수 있다.
  #observed_dwell: 경의중앙 중간역에 실측 추가 정차시간(dwell.py)을 더한다.
  observed_recovery: bool = True
  beam_line_speed: bool = True
  observed_dwell: bool = True
  unfinished_wait_weight: float = 0.01
  max_simulation_s: float = 172800.0
  snapshot_s: float = 5.0
  #열차별 지연 가중치
  ktx_weight: float = 3.0
  itx_weight: float = 2.0
  commuter_weight: float = 1.0
  freight_weight: float = 0.5 #화물은 가장 낮은 우선순위

  def validate(self):
    for f in fields(self):
      value = getattr(self, f.name)
      if isinstance(value, (int, float)) and not math.isfinite(value):
        raise ValueError(f"Non-finite configuration: {f.name}")
    positive = ("route_length_m", "block_length_m", "workers",
                "dt_s", "lookahead_s", "beam_width", "departure_step_s",
                "base_speed_kmh", "line_speed_kmh", "max_update_s",
                "recovery_full_delay_s", "max_simulation_s", "snapshot_s",
                "ktx_weight", "itx_weight", "commuter_weight", "freight_weight",
                "quadratic_weight_scale_s", "overtake_wait_cap_s", "overtake_lookahead_s",
                "random_departure_max_s")
    for name in positive:
      if getattr(self, name) <= 0:
        raise ValueError(f"{name} must be positive")
    for name in ("reaction_s", "safety_margin_m",
                 "departure_window_s", "freight_departure_window_s", "reorder_window_s", "min_update_s", "schedule_margin_s", "delay_trigger_s",
                 "entry_weight", "arrival_weight", "station_weight",
                 "unfinished_wait_weight", "random_departure_mean_s", "random_departure_std_s"):
      if getattr(self, name) < 0:
        raise ValueError(f"{name} must be nonnegative")
    for name in ("beam_width", "departure_step_s", "departure_window_s", "workers", "freight_departure_window_s"):
      if not isinstance(getattr(self, name), int):
        raise ValueError(f"{name} must be an integer")
    if self.random_departure_mean_s > self.random_departure_max_s:
      raise ValueError("random_departure_mean_s must not exceed random_departure_max_s")
    if any(not 0 <= x <= self.freight_departure_window_s for x in self.freight_departure_offsets_s):
      raise ValueError("freight_departure_offsets_s must be within 0..freight_departure_window_s")
    if self.dt_s > 1 or self.min_update_s > self.max_update_s:
      raise ValueError("dt_s must be <= 1; min_update_s <= max_update_s")
    if not 0 < self.recovery_speed_kmh <= self.line_speed_kmh:
      raise ValueError("Invalid recovery_speed_kmh")
    if not 0 < self.schedule_min_speed_kmh <= self.line_speed_kmh:
      raise ValueError("Invalid schedule_min_speed_kmh")
    if not self.base_speed_kmh <= self.line_speed_kmh <= 90:
      raise ValueError("Require base_speed_kmh <= line_speed_kmh <= 90")


def load_config(path=None):
  data = {}
  if path:
    with open(path, encoding="utf-8-sig") as stream:
      data = json.load(stream)
  vehicle_data = data.pop("vehicles", {})
  try:
    config = Config(**data)
  except TypeError as exc:
    raise ValueError(f"Unknown configuration field: {exc}") from exc
  config.validate()
  vehicles = dict(VEHICLES)
  for kind, values in vehicle_data.items():
    if kind not in vehicles:
      raise ValueError(f"Unknown vehicle type: {kind}")
    base = vars(vehicles[kind]).copy()
    base.update(values)
    vehicles[kind] = Vehicle(**base)
  for vehicle in vehicles.values():
    if any(not math.isfinite(v) or v <= 0 for v in vars(vehicle).values()):
      raise ValueError("Vehicle specifications must be finite and positive")
  return config, vehicles
