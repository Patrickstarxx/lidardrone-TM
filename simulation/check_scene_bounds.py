"""Static EGO map coverage check; does not start ROS, Gazebo or a controller."""
import argparse
import json
import math
from pathlib import Path


def vector(value, name):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(f"{name} must have three coordinates")
    value = tuple(float(n) for n in value)
    if not all(math.isfinite(n) for n in value):
        raise ValueError(f"{name} must contain finite coordinates")
    return value


def items(scene):
    for key in ("spawn_xyz_m", "start_xyz_m", "goal_xyz_m"):
        position = vector(scene[key], key)
        yield key, position, position
    for number, position in enumerate(scene.get("geometry_probe_bends_m", []), 1):
        point = vector(position, f"bend {number}")
        yield f"bend {number}", point, point
    names = set()
    for obstacle in scene["obstacles"]:
        name = obstacle["name"]
        if name in names:
            raise ValueError(f"duplicate obstacle: {name}")
        names.add(name)
        center = vector(obstacle["center_m"], f"{name} center")
        size = vector(obstacle["size_m"], f"{name} size")
        if min(size) <= 0:
            raise ValueError(f"{name} size must be positive")
        lo = tuple(c - d / 2 for c, d in zip(center, size))
        hi = tuple(c + d / 2 for c, d in zip(center, size))
        yield name, lo, hi


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path, nargs="+")
    parser.add_argument("--map-size", type=float, nargs=3, default=(20, 12, 6),
                        metavar=("X", "Y", "Z"))
    parser.add_argument("--ground", type=float, default=-0.01)
    parser.add_argument("--xy-padding", type=float, default=0.0,
                        help="Extra map border in horizontal axes only, not a flight clearance")
    args = parser.parse_args()
    if not all(math.isfinite(x) and x > 0 for x in args.map_size):
        parser.error("map size must be finite and positive")
    if not math.isfinite(args.ground) or not math.isfinite(args.xy_padding) or args.xy_padding < 0:
        parser.error("ground must be finite and padding finite and nonnegative")
    x, y, z = args.map_size
    lo, hi = (-x / 2, -y / 2, args.ground), (x / 2, y / 2, args.ground + z)
    padding = (args.xy_padding, args.xy_padding, 0.0)
    failed = False
    for path in args.manifest:
        scene = json.loads(path.read_text())
        if (scene.get("frame"), scene.get("axes"), scene.get("origin_m")) != (
            "world", "ENU", [0, 0, 0]
        ):
            parser.error(f"{path}: unsupported frame, axes, or origin")
        entries = list(items(scene))
        print(f"{path.name}: {len(scene['obstacles'])} obstacles; map {lo} to {hi}")
        for name, lower, upper in entries:
            axes = "".join(
                axis for i, axis in enumerate("xyz")
                if lower[i] - padding[i] <= lo[i] or upper[i] + padding[i] >= hi[i]
            )
            if axes:
                failed = True
                print(f"  OUT {name} ({axes}) {lower} to {upper}")
        low = tuple(min(a[i] for _, a, _ in entries) for i in range(3))
        high = tuple(max(b[i] for _, _, b in entries) for i in range(3))
        width = [2 * (max(abs(low[i]), abs(high[i])) + padding[i]) for i in range(2)]
        print(f"  Static span: X > {width[0]:g}, Y > {width[1]:g}, "
              f"top Z > {high[2]:g}; ground must be below {low[2]:g}")
    return 2 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
