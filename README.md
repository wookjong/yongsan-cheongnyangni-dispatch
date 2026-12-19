# 용산-청량리 배차 시뮬레이터

용산에서 청량리로 가는 하행 12.7 km 구간에서 경의중앙선·수인분당선·ITX-청춘·KTX-이음·화물열차를 함께 운행하고, 지연이 생겼을 때 FCFS(선착순)와 Beam Search 배차를 비교하는 시뮬레이터다. PBL2 팀 저장소(THKim404/railway-scheduling-optimization)의 왕십리-청량리(2.4 km) 모델을 넓힌 것이다.

Python 3.10 이상과 표준 라이브러리만 사용한다. 별도 패키지 설치가 필요하지 않다.

## 빠른 실행

```powershell
python simulate.py run --display live --speed 20
```

`examples/timetable.csv`(07:00-09:00 출발 17편)를 Beam Search로 실행하고 터미널에 열차 위치와 탐색 상황을 보여준다.

| 하고 싶은 일 | 명령 |
|---|---|
| 평일 하루 전체(139편)를 FCFS로 실행 | `python simulate.py run --policy fcfs --timetable examples/real_weekday_dn.csv --display quiet --out runs/weekday` |
| 정상·장애 상황을 FCFS·Beam으로 비교 | `python simulate.py compare --scenario examples/scenario.json --display quiet --out runs/comparison` |
| 무작위 지연 시나리오 반복 비교 | `python simulate.py random-compare --seeds 1 2 3 --count 3 --display quiet --out runs/random` |
| 무작위 출발 지연에서 대피선 추월 사용/미사용 비교 | `python simulate.py random-departure-compare --seeds 1 2 3 --display quiet --out runs/random_departures` |
| 저장한 결과 다시 재생 | `python replay.py runs/weekday --speed 20` |

Beam은 후보를 여러 프로세스에서 동시에 평가한다(`--workers`, 기본 4). 결과는 직렬 실행과 같고 시간만 줄어든다. 17편 비교 한 번에 Beam 실행이 몇 분 걸리므로, 파라미터를 바꿔 볼 때는 짧은 시간표로 먼저 돌린다.

## 폴더 구성

| 위치 | 내용 |
|---|---|
| `rail_dispatch/` | 시뮬레이터 코드 (아래 표) |
| `track.json` | 선로 모델: 역 위치, 폐색, 승강장, 분기 진로 충돌, 열차 종류별 기본 경로 |
| `examples/` | 실행 예시 입력: 평일 시간표, 17편 시간표, 장애 시나리오, 설정 |
| `data/` | 평일 시간표를 만든 원자료(KTX·ITX 회송·화물 역별 시각) |
| `tools/` | 시간표 생성 스크립트 |
| `tests/` | 단위 테스트 |
| `VALIDATION.md` | 실험 결과 |

| 모듈 | 역할 |
|---|---|
| `rail_dispatch/io.py` | 시간표·시나리오 읽기와 검증 |
| `rail_dispatch/config.py` | 실험 파라미터와 차량 성능 |
| `rail_dispatch/track.py` | `track.json`에서 열차 종류별 경로(선로 구간 목록) 만들기 |
| `rail_dispatch/physics.py` | 열차 이동, 선로 점유·예약, 안전 검사 |
| `rail_dispatch/search.py` | 재탐색 계기 판단, Beam Search, 목적함수 |
| `rail_dispatch/output.py` | 터미널 화면, 결과 파일 기록 |
| `rail_dispatch/cli.py` | `run`, `compare`, `random-*` 명령 |
| `rail_dispatch/dwell.py` | 실측 추가 정차시간(기본 꺼짐) |

## 모델

| 항목 | 내용 |
|---|---|
| 구간 | 용산 -> 청량리 하행 선로 하나. 역 위치: 용산 0.0, 이촌 1.9, 서빙고 3.6, 한남 5.5, 옥수 7.1, 응봉 8.9, 왕십리 10.3, 청량리 12.7 km |
| 폐색 | 역 사이 200 m. 갈라지는 역에는 승강장 200 m와 분기 구간 100 m를 둔다 |
| 진입 | 용산 출발 선로 3개(용산선 경의중앙, 용산 시발 ITX·경의중앙, 서울역에서 오는 KTX·화물 통과선)와 왕십리 수인분당 합류. 서로 충돌하는 진로는 동시에 쓸 수 없다 |
| 서울역 접근 | KTX와 화물은 서울역(3.2 km 앞)에서 정지 상태로 출발해 용산을 지난다 |
| 서빙고 | 하행 대피선. 대피선에 들어간 열차만 뒤 열차가 앞지를 수 있다 |
| 왕십리 | 하행 대피선 사용을 가정한다(설정에서 `allow_ws_overtake`를 false로 지정하면 제외). 수인분당은 별도 승강장에서 연결선으로 본선에 합류한다. 반복선 2개(회차 180 s) |
| 청량리 | KTX·화물 3번선(450 m), 경의중앙·ITX 4번선, 수인분당 별도 승강장. 화물은 3번선에 120 s(승무원 교대) 선다. ITX 회송은 통과한다 |
| 순서 | 같은 출발 선로에서는 시간표 순서를 지킨다. 서로 다른 선로 사이에서만 순서를 바꿀 수 있다 |
| 속도 | 선로 최고 90 km/h. 기본은 시간표 추종(다음 역 예정 시각을 지키는 가장 낮은 속도)이다. 늦어도 FCFS는 역 사이를 시간표 속도로 달리고(실측과 같음), Beam은 회복 운전으로 90 km/h까지 가속할 수 있다 |
| 용산 서행 | 용산에서 출발하는 열차는 처음 800 m를 30 km/h 이하로 달린다 |
| 우선순위 | KTX 3, ITX 2, 경의중앙·수인분당 1, 화물 0.5 |

폐색·분기기·승강장 배선·진로 충돌은 v4.6 연구 자료의 가정이며 실제 연동장치를 재현한 것이 아니다. 차량은 일정한 가속도·감속도로 달리고, 구배·곡선·신호 현시는 생략한다.

실측에 맞춘 설정이다. `observed_recovery`, `beam_line_speed`, `observed_dwell`은 기본으로 켜져 있고, `examples/config.json`은 실측 보정 두 개(`observed_recovery`, `observed_dwell`)를 끈 계획값 설정이다(`--config examples/config.json`).

| 설정 | 내용 |
|---|---|
| `observed_recovery` | 늦은 열차도 역 사이를 시간표 속도보다 빨리 달리지 않는다(실측 7일, 역간 주행시간이 시간표와 ±4 s) |
| `beam_line_speed` | `observed_recovery`를 켠 채 Beam의 회복 운전만 90 km/h까지 허용한다(관제가 회복 운전을 지시하는 가정). 끄면 Beam도 가속하지 않는다 |
| `observed_dwell` | 경의중앙 중간역 정차에 실측 추가 정차시간을 더한다(서빙고 2, 옥수 2, 응봉 10 s) |

## 시간표 CSV

UTF-8 CSV이며 다음 네 열이 필수다.

| 열 | 의미 | 예시 |
|---|---|---|
| `train_id` | 열차 ID (중복 불가) | `K5017` |
| `train_type` | `GYEONGUI`, `SUIN`, `KTX`, `ITX`, `ITX_DEAD`(ITX 회송), `FREIGHT` | `GYEONGUI` |
| `scheduled_departure` | 용산(수인분당은 왕십리) 예정 출발·통과 시각 | `07:02:00` |
| `scheduled_arrival` | 청량리 예정 도착 시각 | `07:22:30` |

선택 열이 비어 있으면 `track.json`의 열차 종류별 기본값을 쓴다.

| 열 | 의미 |
|---|---|
| `times` | 역별 예정 시각. 정차역은 출발, 통과역은 통과 시각 (예 `IC=07:06:00 SB=07:08:30`) |
| `stops` | 중간 정차역 코드 (예 `IC SB HN OS EB WS`, 없으면 `-`) |
| `origin` | 출발 선로 `YS-GJ-DN`, `YS-TERM`, `YS-KTX`, `WS-BD-3` |
| `approach` | 외부 접근 선로 (`seoul`) |
| `platform` | 청량리 승강장 `CR-3`, `CR-4`, `CR-BD` 또는 왕십리 반복선 `WS-TB1`, `WS-TB2` |
| `sb_loop`, `sb_wait_s`, `sb_yield` | 서빙고 대피선 사용, 추가 대기시간, 먼저 보낼 열차 ID |
| `length_m`, `weight`, `pass_speed_kmh`, `departure_delay_s` | 편성 길이, 우선순위 가중치, 접근 통과 속도, 출발 지연 |

시각은 `HH:MM:SS`이고, 자정을 넘으면 `24:05:00`처럼 쓴다.

## 실제 평일 시간표

`examples/real_weekday_dn.csv`는 2026년 평일 용산 -> 청량리 하행 139편이다(경의중앙 89, KTX 18, ITX 18, 수인분당 9, ITX 회송 2, 화물 3). `python -m tools.make_real_timetable`로 다시 만든다.

| 열차 | 출처 |
|---|---|
| 경의중앙·ITX-청춘·수인분당 | 코레일 평일 시각표(korail.com, 2026.9.1. 시행), 30 s 단위 |
| KTX-이음 | 레일.블루 운행시각표를 직접 조회한 값(2026-12-14). 같은 시각 두 편은 길이 2배인 한 열차로 합쳤다 |
| ITX-청춘 회송 | 레일.블루 조회값 |
| 화물 3223·3331·3227 | 공공데이터포털 화물열차 운행시간표(15042241). NXLogis에서 2026년 계획과 같음을 확인했다 |

경의중앙이 서빙고에 서 있는 동안 다른 열차가 서빙고를 지나가면, 대피선에서 그 열차를 먼저 보낸다고 본다. 코레일 시각표 엑셀은 저장소 밖 자료라 스크립트를 다시 돌리려면 따로 있어야 한다.

## FCFS와 Beam Search

FCFS는 기본 규칙이다. 시간표 순서대로, 준비되면 바로 출발하고, 모든 열차가 시간표 추종 속도로 달린다.
운행 중 추월도 규칙으로 한다(실제 관제의 운전정리에 해당). 우선순위(가중치)가 더 높은 열차가 앞 열차 때문에 막혔고
앞 열차가 아직 서빙고 대피선 분기 전이면, 앞 열차를 대피선에 세워 뒤 열차가 서빙고를 지날 때까지 기다리게 한다.
`--overtake off`(설정 `allow_overtake`)로 FCFS·Beam 모두 운행 중 추월을 끌 수 있다. 시간표에 있는 대피는 늘 지킨다.

Beam은 FCFS 계획을 기존 계획으로 두고, 다음 네 가지로 벗어나는 편이 나은지 판단한다. 벗어난 판단은 `deviations.json`에 기록된다.

| 판단 | 내용 |
|---|---|
| `order` | 서로 다른 출발 선로 사이의 진입 순서 변경 |
| `hold` | 준비된 열차의 진입을 늦춤. 화물은 0, 1, 3, 5, 10, 15분 뒤 후보를 따로 둔다(`freight_departure_offsets_s`) |
| `speed` | 속도 정책 변경: `base`(45 km/h 고정), `recover`(지연에 비례해 90 km/h까지), `follow`(앞 열차에 맞춤) |
| `overtake` | 앞 열차 때문에 막힌 열차가 있으면 앞 열차를 서빙고 대피선에 세워 먼저 보냄(`allow_overtake`) |

탐색 한 번은 다음 순서로 진행한다.

1. 운행 중인 열차와 앞으로 300초 안에 출발할 열차를 평가 대상으로 잡는다.
2. 아직 진입하지 않은 첫 열차의 진입 시각 후보(0, 5, ..., 20초 뒤)와 순서 변경 후보를 만든다.
3. 각 후보로 전체 열차를 300초 동안 시뮬레이션해 비용을 계산하고, 상위 B개(기본 3)만 남긴다.
4. 막힌 열차가 있고 앞 열차가 아직 서빙고 대피선 분기 전이면 대피선 추월 후보를 더한다. 이 후보는 최대 1800초까지 길게 예측해 비교한다.
   곧 출발할 화물이 있으면 예측 시간을 화물 후보 범위만큼(900초) 늘리고, 화물이 맨 앞이면 900초 안의 다른 선로 열차를 먼저 보낼 수 있다.
5. 운행 중인 열차를 청량리에 가까운 순서로 하나씩 꺼내 속도 정책을 바꿔 보고 다시 상위 B개만 남긴다.
6. 가장 좋은 계획이 기존 계획보다 비용이 낮을 때만 적용한다.

탐색은 새 열차 등장, 진입 시각 도래, 앞 열차 때문에 막힘, 지연 발생, 예측보다 10초 넘게 늦을 열차 발견 등 사건이 생길 때 다시 한다(최소 15초, 최대 30초 간격).

목적함수는 열차별 가중치를 곱한 시간표 편차의 합이다.

$$J=\sum_i w_i\left(|d_i-d_i^0|+|a_i-a_i^0|+\sum_{s}|t_{i,s}-t_{i,s}^0|\right)$$

d는 진입, a는 청량리 도착, $t_{i,s}$는 중간역 출발·통과 시각이다. 늦을 열차일수록 가중치를 키운다.
예측 도착 지연이 $\Delta_i$이면 $w_i(t)=w_i\left[1+(\max(0,\Delta_i)/60)^2\right]$ 이다(`quadratic_weight_scale_s`).

`random-departure-compare`는 모든 열차에 같은 seed의 출발 지연(평균 161.4 s, 표준편차 31.9 s, 0~1800 s로 자른 정규분포)을
넣고, 대피선 추월을 쓸 때와 안 쓸 때의 Beam 결과를 비교한다. 분포는 실측 7일의 일별 평균 지연에서 추정한 값이다.

## 안전 모델

열차는 선두 위치 x와 길이 l로 `[x-l, x)`에 걸친 선로 구간을 점유한다. 매 1초 단계마다 앞 열차부터 전방 구간을 예약하고, 예약한 끝 안에서 멈출 수 있는 속도만 허용한다. 달리는 열차가 이미 예약한 구간 중 제동해도 앞에 설 수 없는 구간은 다음 단계에도 그 열차 것으로 둔다(접근 쇄정).

$$d_{\mathrm{stop}}=v\tau+\frac{v^2}{2b}+m \qquad (\tau=1\ \mathrm{s},\ m=10\ \mathrm{m})$$

별도 검사가 매 단계 구간 중복, 예약 없는 진입, 추월, 속도·가감속도 초과를 확인하고, 위반이 있으면 `failure.json`을 남기고 멈춘다.

## 지연 시나리오

```json
[
  {"train_id": "K6026", "kind": "departure", "duration_s": 300},
  {"train_id": "K5701", "kind": "stop", "at_position_m": 5629, "duration_s": 300},
  {"train_id": "K5035", "kind": "slow", "at_time": "07:40:00", "duration_s": 90, "speed_kmh": 30}
]
```

| 종류 | 내용 |
|---|---|
| `departure` | 출발 준비를 늦춘다 |
| `stop` | 그 위치(또는 시각)에서 제동해 정지하고, 지정 시간 뒤 다시 출발한다 |
| `slow` | 지정 시간 동안 속도 상한을 낮춘다 |

운행 중 지연은 일어나기 전까지 탐색에 알려지지 않는다.

## 출력 파일

| 파일 | 내용 |
|---|---|
| `results.csv` | 열차별 예정·실제 진입/도착, 편차, 중간역 편차 합 |
| `summary.json` | 목적함수, 총 도착 지연, 탐색 횟수·시간, 벗어난 판단 횟수 |
| `trajectory.csv` | 5초마다 위치·속도·목표속도 |
| `events.jsonl` | 진입, 구간 반환, 지연, 도착 같은 사건 |
| `search.jsonl` | 탐색마다 이유, 후보 수, 선택한 계획 |
| `deviations.json` | Beam이 FCFS에서 벗어난 판단 |
| `comparison.csv/json` | `compare`의 정책 비교와 다른 열차로 번진 지연 |

## 테스트

```powershell
python -m unittest discover -s tests -t .
```
