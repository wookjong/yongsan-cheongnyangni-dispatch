"""테스트할 구현 폴더를 import 경로에 넣는다. 기본은 이 저장소(tests/의 부모), RAIL_DISPATCH_DIR로 바꾼다."""
import os
import sys
from pathlib import Path

ROOT = Path(os.environ.get("RAIL_DISPATCH_DIR", Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(ROOT))
