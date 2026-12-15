#!/usr/bin/env python3
"""Launch the same world with a selected camera pose, leaving the source file untouched."""

import argparse
import subprocess
import tempfile
from pathlib import Path
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
CAMERAS = {
    "aisle": "2.9 2.7 2.38 0 0.038 1.576",
    "yard": "42.2 2.8 11.9 0 0.429 1.844",
    "truck": "43.5 4.1 5.25 0 0.257 0.887",
    "forklift": "43.32 19.78 4.24 0 0.492 2.339",
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("camera", choices=list(CAMERAS))
    camera = parser.parse_args().camera
    tree = ET.parse(ROOT / "industrial_park.world")
    tree.find("./world/gui/camera/pose").text = CAMERAS[camera]
    with tempfile.TemporaryDirectory(prefix="tm-park-view-") as work:
        world = Path(work) / "industrial_park.world"
        tree.write(world, encoding="utf-8", xml_declaration=True)
        try:
            return subprocess.call(["gazebo", "--verbose", str(world)])
        except KeyboardInterrupt:
            return 130


if __name__ == "__main__":
    raise SystemExit(main())
