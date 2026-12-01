"""pytest setup for the adversarial suite: self-sufficient imports + build identity.

* ../protocol (echomaze_proto) is put on sys.path, so no manual PYTHONPATH is needed.
* The sha256 of the native_sim binary under test is printed and recorded in the report header at session
  start; if ECHOMAZE_EXPECT_SHA is set and differs, the whole session fails before any test runs.
"""
import hashlib
import os
import sys

import pytest

_HERE = os.path.dirname(os.path.abspath(__file__))
_PROTO = os.path.abspath(os.path.join(_HERE, "..", "..", "protocol"))
if os.path.isdir(_PROTO) and _PROTO not in sys.path:
    sys.path.insert(0, _PROTO)

_BINARY = os.environ.get(
    "ECHOMAZE_NATIVE_SIM",
    os.path.join(_HERE, "..", ".pio", "build", "native_sim", "program"),
)
BINARY_SHA256 = None


def _sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def pytest_sessionstart(session):
    global BINARY_SHA256
    path = os.path.abspath(_BINARY)
    if not os.path.exists(path):
        return  # test_adversarial.py asserts the binary exists with a clear message
    BINARY_SHA256 = _sha256(path)
    print(f"\n[adversarial] binary under test: {path}\n[adversarial] sha256: {BINARY_SHA256}", flush=True)
    expect = os.environ.get("ECHOMAZE_EXPECT_SHA")
    if expect and expect.lower() != BINARY_SHA256:
        pytest.exit(f"binary sha256 {BINARY_SHA256} != ECHOMAZE_EXPECT_SHA {expect.lower()}", returncode=3)


def pytest_report_header(config):
    return f"native_sim under test: {os.path.abspath(_BINARY)} sha256={BINARY_SHA256}"
