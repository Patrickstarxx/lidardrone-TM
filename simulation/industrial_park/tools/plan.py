#!/usr/bin/env python3
"""Generate a metric vector plan from the checked SDF colliders and clear prisms."""

import sys
from pathlib import Path
from xml.etree import ElementTree as ET

from check import WORLD, ZONES, load_asset, model_file, place_shape, transform, vec

S = 11.8


def X(v):
    return 286 + S * v


def Y(v):
    return 865 - S * v


INK = "#183149"
sub = "#476176"
teal = "#007e7a"
blue = "#1e61af"
orange = "#bd5b22"
svg = ET.Element(
    "svg", xmlns="http://www.w3.org/2000/svg", width="1600", height="1160", viewBox="0 0 1600 1160"
)
ET.SubElement(svg, "title").text = "TM 工业园区坐标与通道 / Gazebo Classic 11"
body = ET.SubElement(svg, "g", {"font-family": "Noto Sans CJK SC, Microsoft YaHei, sans-serif"})


def e(tag, **kv):
    return ET.SubElement(body, tag, {k.replace("_", "-"): str(v) for k, v in kv.items()})


def text(x, y, msg, size=18, color=INK, anchor="start", weight=400):
    node = e("text", x=x, y=y, fill=color, font_size=size, font_weight=weight, text_anchor=anchor)
    node.text = str(msg)
    return node


def rect(x, y, w, h, fill, r=0, **extra):
    e("rect", x=x, y=y, width=w, height=h, fill=fill, rx=r, **extra)


def area(x0, x1, y0, y1, fill, **extra):
    rect(X(x0), Y(y1), (x1 - x0) * S, (y1 - y0) * S, fill, **extra)


def line(p, q, c, w=1, dash="none"):
    e("line", x1=p[0], y1=p[1], x2=q[0], y2=q[1], stroke=c, stroke_width=w, stroke_dasharray=dash)


def label(x, y, t, size=18, c="white"):
    text(X(x), Y(y) + 0.34 * size, t, size, c, "middle", 700)


def badge(x, y, t):
    e("circle", cx=X(x), cy=Y(y), r=14, fill=teal, stroke="white", stroke_width=2)
    label(x, y, t, 15)


rect(0, 0, 1600, 1160, "#f3f6f8")
text(62, 69, "工业园区通道与坐标", 35, INK, weight=700)
text(436, 69, "TM  /  01", 21, teal, weight=700)
text(1536, 64, "GAZEBO CLASSIC 11     ·     SDF 1.6     ·     m", 18, sub, "end", 600)
rect(50, 104, 1070, 1012, "white", 18)
rect(1140, 104, 411, 1012, "white", 18)
area(-15.8, 68, -17.8, 61.5, "#e8efea")
area(-14, 66, -6, 60, "#f0f2f4")
for x in range(-10, 67, 5):
    line((X(x), Y(60)), (X(x), Y(-17.5)), "#d5dee4", 0.77)
    if x % 10 == 0:
        text(X(x), Y(60) - 18, x, 15, sub, "middle")
for y in range(-15, 61, 5):
    line((X(-14), Y(y)), (X(66), Y(y)), "#d5dee4", 0.77)
    if y % 10 == 0:
        text(X(-14) - 25, Y(y) + 5, y, 15, sub, "end")
text(X(66), Y(60) - 18, "+X", 16, sub, "middle", 700)
text(77, 134, "+Y", 16, sub, "middle", 700)
for x0, x1, y0, y1 in [
    (-15.8, 68, -17.5, -8.5),
    (18.2, 25.8, -6, 51),
    (45.1, 52.9, 1.4, 51),
    (18.2, 52.9, 50.9, 58.6),
    (30, 38, -8.5, 4.8),
    (38, 45.1, 1.4, 4.8),
]:
    area(x0, x1, y0, y1, "#c3d0db")
line((X(-15.8), Y(-13)), (X(68), Y(-13)), "white", 2, "19 10")
for name, (a, b, c, d, h) in ZONES.items():
    area(a, b, c, d, "#a9e0d7", stroke="#3ba79d", stroke_width=0.8, fill_opacity=".76")
for x0, y0, x1, y1 in [
    (2.9, 6.6, 2.9, 54.7),
    (22, 6.6, 22, 54.7),
    (47.15, 6.6, 47.15, 54.7),
    (2.9, 54.7, 47.15, 54.7),
    (1, 6.6, 47.15, 6.6),
    (5.2, 0, 5.2, 6.6),
    (34, -13, 34, 6.6),
]:
    line((X(x0), Y(y0)), (X(x1), Y(y1)), teal, 1.75, "6 6")

cache = {}
for item in ET.parse(WORLD).findall("world/include"):
    name = item.findtext("name")
    folder = model_file(item.findtext("uri"))
    if name == "site":
        continue
    if folder not in cache:
        cache[folder] = load_asset(folder)
    pose = vec(item.findtext("pose"), 6)
    color = INK
    if name.startswith("tree") or name == "planting":
        color = "#89a384"
    if name.startswith(("lamp", "fence", "entry", "guardrails")):
        color = "#657886"
    if name.endswith("container") or name.startswith(
        ("truck", "forklift", "jack", "freight", "pallets")
    ):
        color = orange
    vertices, triangles, shapes = cache[folder]
    if shapes[0][0] == "mesh":
        # Draw the union of projected face bounds. A single enclosing perimeter
        # rectangle would incorrectly paint the entire park, including the gate.
        points = [transform(pose, v) for v in vertices]
        if name.startswith("tree"):
            # Only show tree canopies within this plan's framing.
            if not (-15.8 <= pose[0] <= 68 and pose[1] <= 61.5):
                continue
            radius = max(((x - pose[0]) ** 2 + (y - pose[1]) ** 2) ** 0.5 for x, y, z in points)
            e("circle", cx=X(pose[0]), cy=Y(pose[1]), r=radius * S, fill=color)
            continue
        path = set()
        for face in triangles:
            u, v, _ = zip(*(points[j] for j in face))
            dx = (max(u) - min(u)) * S
            dy = (max(v) - min(v)) * S
            if dx > 0.02 and dy > 0.02:
                path.add(f"M{X(min(u)):.2f} {Y(max(v)):.2f}h{dx:.2f}v{dy:.2f}h-{dx:.2f}Z")
        e("path", d="".join(sorted(path)), fill=color)
        continue
    for shape in shapes:
        _, kind, (x, y, z), h, axis, (rx, ry, rz) = place_shape(name, pose, shape)
        if x - rx < -15.8 or x + rx > 68 or y + ry > 61.5:
            continue
        if kind == "cylinder" and abs(axis[2][2]) > 0.999999:
            e("circle", cx=X(x), cy=Y(y), r=max(1.2, S * rx), fill=color)
        else:
            area(x - rx, x + rx, y - ry, y + ry, color)
e("circle", cx=X(0), cy=Y(0), r=3.7 * S, fill=blue)
e(
    "circle",
    cx=X(0),
    cy=Y(0),
    r=3.01 * S,
    stroke="white",
    stroke_width=1.6,
    stroke_dasharray="20 8",
    fill="none",
)
label(0, 0, "H", 25)
area(4.16, 6.24, -1.28, 1.28, blue)
label(5.2, 0, "R", 16)
for x, y, n in [(-6.5, 31, "A1"), (11.5, 31, "A2"), (35.8, 44, "D3")]:
    label(x, y, n, 27)
    label(x, y - 2.7, "仓库" if n != "D3" else "配送仓", 17, "#dbebf4")
label(59.3, 29, "办公楼", 18)
label(42, -3, "门岗", 14)
label(35.8, 29.6, "装卸场", 17, orange)
for x, y, n in [
    (2.9, 38, "1"),
    (22, 38, "2"),
    (47.15, 38, "3"),
    (34, -1.4, "4"),
    (15, 6.6, "5"),
    (14, 54.7, "6"),
]:
    badge(x, y, n)
for i in range(2):
    rect(X(-11 + 5 * i), Y(-15.86), 5 * S, 5, INK if i == 0 else "white")
text(X(-11), Y(-14.9), "0", 13, INK)
text(X(-1), Y(-14.9), "10 m", 13, INK, "end")
text(X(36), Y(-15.9), "外部道路", 16, sub, "middle", 600)
text(1174, 163, "地面基准", 24, INK, weight=700)
text(1174, 203, "H   起始坪中心", 18, blue, weight=600)
text(1518, 203, "(0, 0)", 18, INK, "end")
text(1174, 241, "R   地面机器人", 18, blue, weight=600)
text(1518, 241, "(5.2, 0)", 18, INK, "end")
text(1174, 284, "路面 Z = 0，朝园区内部为 +Y。", 17, sub)
line((1174, 315), (1518, 315), "#d3dfe3")
text(1174, 362, "已检查的净空带", 23, INK, weight=700)
text(1174, 401, "名称", 16, sub)
text(1518, 401, "宽度 × 高度（m）", 16, sub, "end")
for i, (n, k) in enumerate(
    [
        ("仓间窄通道", "aisle"),
        ("中央主路", "main"),
        ("货车道西侧", "truck_lane"),
        ("门岗入口", "gate"),
        ("前横通道", "south_link"),
        ("后横通道", "north_link"),
    ]
):
    y = 445 + 53 * i
    e("circle", cx=1186, cy=y - 6, r=12, fill=teal)
    text(1186, y - 1, i + 1, 14, "white", "middle", 700)
    text(1210, y, n, 17, INK, weight=500)
    a, b, c, d, h = ZONES[k]
    text(1518, y, f"{min(b - a, d - c):.2f} × {h:.1f}", 18, teal, "end", 600)
line((1174, 751), (1518, 751), "#d3dfe3")
text(1174, 798, "图例", 23, INK, weight=700)
for j, (color, msg) in enumerate(
    [
        ("#a9e0d7", "通过几何检查的矩形区域"),
        (INK, "建筑物和月台"),
        (orange, "车辆、货物和托盘"),
        ("#657886", "围栏、道闸和路灯"),
    ]
):
    y = 845 + j * 39
    rect(1175, y - 16, 23, 17, color, 3)
    text(1213, y, msg, 17, sub)
text(1174, 1027, "虚线用于方位参考。净空按矩形区域", 16, sub)
text(1174, 1055, "核验，未计入车辆转弯半径。", 16, sub)
text(1174, 1083, "坐标取自仿真布局，非实地测绘。", 16, sub)
target = Path(sys.argv[1]) if len(sys.argv) == 2 else None
if target is None or target.exists():
    raise SystemExit("Usage: plan.py NEW_OUTPUT.svg")
ET.ElementTree(svg).write(target, encoding="utf-8", xml_declaration=True)
