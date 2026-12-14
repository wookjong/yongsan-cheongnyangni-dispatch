# PBL2 추가 테스트

팀 구현 폴더(`../PBL2_feedback`, `../PBL2_route`)에 넣지 않고 따로 모아 둔 테스트다. 팀 원본 테스트는 각 구현 폴더의 `tests/test_simulator.py`에 그대로 있다.

| 파일 | 대상 |
|---|---|
| `test_feedback.py` | 시간표 추종 속도, 회복 상한, FCFS/Beam 역할, 무작위 지연 비교 (왕십리 모델 `PBL2_feedback`에서만 실행) |
| `test_route_world.py` | 용산->청량리 World: 선로 수, 진입(서울역 KTX·용산 진로 충돌·진입 역별 토큰·왕십리 합류), 지연(장애 정차·서행·회복 상한·불가능한 시간표), 선로 사용(서빙고 대피선 추월·청량리 승강장·수인분당 회차·화물 통과), 독립 안전 검사, Beam/FCFS, CSV 경로 열. 팀 원본 테스트(왕십리 모델)를 새 경로로 옮긴 검사 포함 |
| `test_track.py` | 용산->청량리 선로 모델(`PBL2_route`에만 있음, 없으면 건너뜀) |
| `target.py` | 테스트할 구현 폴더를 import 경로에 넣는다 |

```powershell
python -m unittest discover -s .
$env:RAIL_DISPATCH_DIR = "..\PBL2_feedback"; python -m unittest discover -s .
```

기본 대상은 `../PBL2_route`다.
