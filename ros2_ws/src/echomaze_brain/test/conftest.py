import sys
from pathlib import Path

PACKAGE_DIR = Path(__file__).resolve().parent.parent
if str(PACKAGE_DIR) not in sys.path:
    sys.path.insert(0, str(PACKAGE_DIR))

# The repo root holds the `tools` package (tools/gen_maze_world.py, used by test_manual_pose_unknown.py): no PYTHONPATH needed.
REPO_ROOT = Path(__file__).resolve().parents[4]
if (REPO_ROOT / "tools").is_dir() and str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
