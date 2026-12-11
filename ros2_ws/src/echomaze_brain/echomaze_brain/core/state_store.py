"""Durable brain state: the last known position, the maze geometry and the mission in progress.

Written with the write-to-temp / fsync / os.replace pattern, so a crash or power loss leaves either the previous file
or the new one, never a torn mix: os.replace is an atomic rename on POSIX (Python docs, os.replace: "the renaming will
be an atomic operation (this is a POSIX requirement)"; POSIX rename(2): the destination is replaced atomically). The
fsync before the rename makes the new contents durable first (Linux fsync(2)). A missing or unreadable file is
treated as "nothing saved", never as an error that blocks the robot.
"""
from __future__ import annotations

import json
import os
import tempfile
from typing import Optional

SCHEMA = 1


def save_state(path: str, state: dict) -> None:
    if not path:
        return
    directory = os.path.dirname(os.path.abspath(path))
    os.makedirs(directory, exist_ok=True)
    payload = dict(state, schema=SCHEMA)
    fd, tmp = tempfile.mkstemp(prefix=".brain_state.", suffix=".tmp", dir=directory)
    try:
        with os.fdopen(fd, "w") as f:
            json.dump(payload, f, indent=1, sort_keys=True)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def load_state(path: str) -> Optional[dict]:
    if not path or not os.path.exists(path):
        return None
    try:
        with open(path) as f:
            data = json.load(f)
    except (OSError, ValueError):
        return None
    if not isinstance(data, dict) or data.get("schema") != SCHEMA:
        return None
    return data
