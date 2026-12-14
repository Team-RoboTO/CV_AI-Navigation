#!/usr/bin/env python3
"""Apre RViz2 con il display Image già configurato."""
from pathlib import Path
import subprocess
import tempfile

CONFIG = """
Visualization Manager:
  Class: ""
  Global Options:
    Fixed Frame: camera_color_optical_frame
  Displays:
    - Class: rviz_default_plugins/Image
      Name: Fragole
      Enabled: true
      Value: true
      Topic:
        Value: /strawberry/annotated
        Depth: 1
        Reliability Policy: Reliable
        Durability Policy: Volatile
"""


def main():
    with tempfile.TemporaryDirectory() as folder:
        config = Path(folder) / "fragole.rviz"
        config.write_text(CONFIG)
        try:
            return subprocess.call(["rviz2", "-d", str(config)])
        except KeyboardInterrupt:
            return 0


if __name__ == "__main__":
    raise SystemExit(main())
