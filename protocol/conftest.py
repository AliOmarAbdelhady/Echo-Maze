"""
protocol/conftest.py
Ensures echomaze_proto is importable during pytest runs.
"""
import sys
from pathlib import Path

PROTOCOL_DIR = Path(__file__).resolve().parent
if str(PROTOCOL_DIR) not in sys.path:
    sys.path.insert(0, str(PROTOCOL_DIR))
