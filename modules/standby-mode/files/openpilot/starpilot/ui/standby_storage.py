"""Saved choices of Standby Mode and See-Through Screen.

At every start StarPilot deletes what it does not list from its own settings folder, so these have a folder of their own: one small file
per choice, written the way StarPilot writes its settings.
"""

import json
import os
from pathlib import Path

from openpilot.common.utils import atomic_write

FOLDER = Path("/data/starpilot/standby-mode")


def path(key: str) -> Path:
  return FOLDER / key


def save(key: str, value: int | dict) -> None:
  """The comma's screen and Galaxy are separate programs, so each choice is replaced whole. Raises OSError when it could not be."""
  FOLDER.mkdir(parents=True, exist_ok=True)
  with atomic_write(str(path(key)), "wb", overwrite=True) as file:
    file.write(json.dumps(value).encode())
    file.flush()
    os.fsync(file.fileno())
