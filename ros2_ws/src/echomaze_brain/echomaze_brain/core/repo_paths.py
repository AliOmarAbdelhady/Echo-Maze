"""Locate files shipped in the EchoMaze checkout (the ml/ models) without hard-coded home directories.

Resolution order: $ECHOMAZE_ROOT, else the first parent of this file that holds ``ml/`` (works from the
source tree and from a colcon --symlink-install), else the current working directory.
"""
from __future__ import annotations

import os


def repo_root() -> str:
    env = os.environ.get("ECHOMAZE_ROOT")
    if env:
        return env
    here = os.path.dirname(os.path.realpath(__file__))
    while True:
        if os.path.isdir(os.path.join(here, "ml")):
            return here
        parent = os.path.dirname(here)
        if parent == here:
            return os.getcwd()
        here = parent


def repo_path(*parts: str) -> str:
    return os.path.join(repo_root(), *parts)


ACOUSTIC_MODEL_DEFAULT = repo_path("ml", "acoustic", "models", "acoustic_v1.json")

__all__ = ["ACOUSTIC_MODEL_DEFAULT", "repo_path", "repo_root"]
