"""Deterministic XYZ fixture for known-box truth baselines; never sensor data."""
import argparse
import csv
from dataclasses import dataclass
import hashlib
import itertools
import json
import math
from pathlib import Path
import sys


def vec3(values, label):
    if not isinstance(values, list) or len(values) != 3:
        raise ValueError(f"{label} must be a three-vector")
    vector = tuple(float(value) for value in values)
    if not all(math.isfinite(value) for value in vector):
        raise ValueError(f"{label} must be finite")
    return vector


@dataclass(frozen=True)
class Box:
    name: str
    center: tuple
    size: tuple

    def counts(self, spacing):
        return tuple(max(1, math.ceil(d / spacing - 1e-12)) for d in self.size)

    def xyz(self, spacing):
        axes = tuple(
            tuple(c - d / 2 + (j + 0.5) * d / n for j in range(n))
            for c, d, n in zip(self.center, self.size, self.counts(spacing))
        )
        return itertools.product(*axes)


def load_boxes(manifest):
    if (manifest.get("frame"), manifest.get("axes"), manifest.get("origin_m")) != (
        "world", "ENU", [0, 0, 0]
    ):
        raise ValueError("known obstacle fixture requires the world ENU frame at origin zero")
    entries = manifest["obstacles"]
    if not isinstance(entries, list) or not entries:
        raise ValueError("obstacles must be a nonempty list")
    unique = set()
    boxes = []
    for entry in entries:
        name = entry["name"]
        if not isinstance(name, str) or not name.strip() or name in unique:
            raise ValueError(f"missing or repeated obstacle name: {name!r}")
        if name == manifest.get("floor", {}).get("name"):
            raise ValueError("floor must be declared separately, not as an obstacle")
        unique.add(name)
        center = vec3(entry["center_m"], name + " center")
        size = vec3(entry["size_m"], name + " size")
        if min(size) <= 0:
            raise ValueError(f"{name}: size must be positive")
        boxes.append(Box(name, center, size))
    return tuple(boxes)


def plan_counts(boxes, spacing, max_points=500_000):
    if not math.isfinite(spacing) or spacing <= 0 or max_points <= 0:
        raise ValueError("spacing and max_points must be positive")
    counts = {box.name: math.prod(box.counts(spacing)) for box in boxes}
    if sum(counts.values()) > max_points:
        raise ValueError("point budget exceeded; increase spacing or choose a higher explicit cap")
    return counts


def iter_xyz(boxes, spacing=0.1, max_points=500_000):
    """Yield occupied-cell centres within every declared box, floor excluded."""
    boxes = tuple(boxes)
    plan_counts(boxes, spacing, max_points)
    for box in boxes:
        yield from box.xyz(spacing)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--spacing", type=float, default=0.1)
    parser.add_argument("--max-points", type=int, default=500_000)
    parser.add_argument("--csv", action="store_true", help="emit XYZ CSV to stdout")
    args = parser.parse_args()
    try:
        raw = args.manifest.read_bytes()
        boxes = load_boxes(json.loads(raw))
        counts = plan_counts(boxes, args.spacing, args.max_points)
    except (OSError, ValueError, KeyError, TypeError, OverflowError) as exc:
        parser.error(str(exc))
    if args.csv:
        writer = csv.writer(sys.stdout)
        writer.writerow(("x_m", "y_m", "z_m"))
        writer.writerows(iter_xyz(boxes, args.spacing, args.max_points))
    else:
        print(json.dumps({
            "kind": "known_obstacles_fixture",
            "frame": "world",
            "manifest_sha256": hashlib.sha256(raw).hexdigest(),
            "spacing_max_m": args.spacing,
            "counts": counts,
            "total_points": sum(counts.values())
        }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
