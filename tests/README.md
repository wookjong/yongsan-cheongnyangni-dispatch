# 테스트

용산->청량리 모델 테스트와 실제 평일 시간표 자료다. 왕십리->청량리 팀 원본 테스트(`test_simulator.py`)는 원래 저장소(THKim404/railway-scheduling-optimization)에 있다.

| 파일 | 대상 |
|---|---|
| `test_feedback.py` | 시간표 추종 속도, 회복 상한, FCFS/Beam 역할, 무작위 지연 비교 (왕십리 모델 `PBL2_feedback`에서만 실행) |
| `test_route_world.py` | 용산->청량리 World: 선로 수, 진입(서울역 KTX·용산 진로 충돌·진입 역별 토큰·왕십리 합류), 지연(장애 정차·서행·회복 상한·불가능한 시간표), 선로 사용(서빙고 대피선 추월·청량리 승강장·수인분당 회차·화물 정차·회송 통과), 독립 안전 검사, Beam/FCFS, CSV 경로 열. 팀 원본 테스트(왕십리 모델)를 새 경로로 옮긴 검사 포함 |
| `test_track.py` | 용산->청량리 선로 모델 |
| `make_real_timetable.py` | `data/`와 코레일 시각표 엑셀(저장소 밖)로 `data/real_weekday_dn.csv`를 만든다 |
| `target.py` | 테스트할 구현 폴더를 import 경로에 넣는다 |

```powershell
python -m unittest discover -s tests
```

저장소 루트에서 실행한다. 기본 대상은 이 저장소이고, 다른 구현 폴더는 `RAIL_DISPATCH_DIR`로 지정한다(`test_feedback.py`는 왕십리 모델에서만 돈다).
