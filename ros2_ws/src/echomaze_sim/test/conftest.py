"""Path setup so the suite runs as documented from any directory, without a hand-set PYTHONPATH:
the package dir (echomaze_sim) and the repo root (the `tools` package: tools/gen_maze_world.py)."""
import sys
from pathlib import Path

PACKAGE_DIR = Path(__file__).resolve().parent.parent
REPO_ROOT = Path(__file__).resolve().parents[4]
for _p in (PACKAGE_DIR, REPO_ROOT):
    if (_p / ("tools" if _p == REPO_ROOT else "echomaze_sim")).is_dir() and str(_p) not in sys.path:
        sys.path.insert(0, str(_p))
