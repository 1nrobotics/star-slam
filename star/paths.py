"""Filesystem layout. All data lives under $STAR_DATA_ROOT (default ~/star_data)."""
import os
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent


def data_root() -> Path:
    return Path(os.environ.get("STAR_DATA_ROOT", Path.home() / "star_data")).expanduser()


def runs_root() -> Path:
    return data_root() / "runs"
