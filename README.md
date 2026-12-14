# PBL2 추가 테스트

팀 구현 폴더(`../PBL2_feedback`, `../PBL2_route`)에 넣지 않고 따로 모아 둔 테스트다. 팀 원본 테스트는 각 구현 폴더의 `tests/test_simulator.py`에 그대로 있다.

| 파일 | 대상 |
|---|---|
| `test_feedback.py` | 시간표 추종 속도, 회복 상한, FCFS/Beam 역할, 무작위 지연 비교 |
| `test_track.py` | 용산->청량리 선로 모델(`PBL2_route`에만 있음, 없으면 건너뜀) |
| `target.py` | 테스트할 구현 폴더를 import 경로에 넣는다 |

```powershell
python -m unittest discover -s .
$env:RAIL_DISPATCH_DIR = "..\PBL2_feedback"; python -m unittest discover -s .
```

기본 대상은 `../PBL2_route`다.
