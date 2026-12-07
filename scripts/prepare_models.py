#!/usr/bin/env python3
"""Expand the shared compressed STL into the Gazebo model directory."""
import gzip
import shutil
from pathlib import Path

root = Path(__file__).resolve().parents[1] / "models" / "lep_insulator" / "meshes"
source = root / "isolator.stl.gz"
target = root / "isolator.stl"
if not target.exists():
    with gzip.open(source, "rb") as src, target.open("wb") as dst:
        shutil.copyfileobj(src, dst, 1024 * 1024)
print(target)
