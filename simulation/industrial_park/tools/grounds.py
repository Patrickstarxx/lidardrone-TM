"""The survey-free, metric site plan. +Y runs from the front entrance to the rear."""

from math import atan2, ceil, cos, hypot, pi, sin
from random import Random

from buildings import bollard, railing, streetlight
from mesh import Mesh, rotate


def pave_tiles(m, mat, x1, y1, x2, y2, z, dx, dy):
    nx, ny = ceil((x2 - x1) / dx), ceil((y2 - y1) / dy)
    a, b = (x2 - x1) / nx, (y2 - y1) / ny
    for i in range(nx):
        for j in range(ny):
            m.floor(mat, x1 + (i + 0.5) * a, y1 + (j + 0.5) * b, z, a, b)


def edge(m, x, y, w, h, material="line", gap=0):
    for sign in (-1, 1):
        if not gap:
            m.floor(material, x, y + sign * h / 2, 0.015, w, 0.115)
        else:
            for i in (-1, 1):
                m.floor(
                    material, x + i * (w + gap) / 4, y + sign * h / 2, 0.015, (w - gap) / 2, 0.115
                )
        m.floor(material, x + sign * w / 2, y, 0.015, 0.115, h)


def arrow(m, x, y, s=1):
    m.floor("line", x, y - 0.25 * s, 0.023, 0.32, 2.05)
    m.face(
        "line",
        [
            (x - 0.74 * s, y + 0.55 * s, 0.024),
            (x + 0.74 * s, y + 0.55 * s, 0.024),
            (x, y + 1.59 * s, 0.024),
        ],
    )


def paving():
    m = Mesh()
    m.shadow = False
    # One continuous drive surface from the outside road to the loading yard.
    # The grass, paving, paint and stencils are purely visual.
    m.hit(25, 27, -0.25, 280, 230, 0.50)
    pave_tiles(m, "grass", -115, -88, 165, 142, -0.0225, 13, 12)
    pave_tiles(m, "slab", -14, -6, 66, 60, -0.003, 4, 4)
    pave_tiles(m, "asphalt", -115, -17.5, 165, -8.5, 0.004, 8, 5)
    pave_tiles(m, "asphalt", 18.2, -5.95, 25.8, 50.9, 0.004, 4, 7)
    pave_tiles(m, "asphalt", 45.1, 1.4, 52.9, 50.9, 0.004, 4, 7)
    pave_tiles(m, "asphalt", 18.2, 50.9, 52.9, 58.6, 0.004, 6, 4)
    pave_tiles(m, "asphalt", 30, -8.5, 38, 4.8, 0.004, 4, 5)
    pave_tiles(m, "asphalt", 38, 1.4, 45.1, 4.8, 0.004, 4, 5)
    # Chamfer the inside corner of the gate apron.
    m.face("asphalt", [(36, 4.8, 0.004), (45.1, 4.8, 0.004), (45.1, 8.0, 0.004)])
    for i in range(-21, 34):
        m.floor("yellow", i * 5, -13, 0.015, 2.65, 0.14)
    m.floor("line", 25, -17.2, 0.015, 280, 0.16)
    m.floor("line", -42.6, -8.81, 0.015, 144.8, 0.16)
    m.floor("line", 101.6, -8.81, 0.015, 126.8, 0.16)
    for s in (-1, 1):
        m.floor("line", 34 + s * 3.82, -3.56, 0.015, 0.14, 10)
        m.floor("yellow", 22 + s * 3.67, 30.6, 0.021, 0.123, 39.9)
        m.floor("line", 49 + s * 3.75, 28.2, 0.021, 0.14, 44.6)
        m.floor("line", 35.5, 54.75 + s * 3.65, 0.021, 19.2, 0.134)
        m.floor("yellow", 2.5 + 2.42 * s, 30.5, 0.015, 0.088, 38.85)
    for i in range(13):
        y = 4 + i * 4.05
        if not any(abs(y - k) < 2.1 for k in (8.25, 34)):
            m.floor("yellow", 22, y, 0.021, 0.135, 2.0)
    for y in (8.25, 34):
        for j in range(-5, 6):
            m.floor("line", 22 + j * 0.637, y, 0.021, 0.332, 1.81)
    for i in range(6):
        m.floor("yellow", 26 + i * 4, 54.75, 0.021, 1.92, 0.135)
    for y in (12, 24, 34, 45):
        arrow(m, 47.15, y)
        if y > 14:
            arrow(m, 50.9, y, -1)
    m.floor("line", 50.75, 8, 0.021, 3.36, 0.16)
    for x in (30.8, 34.85, 38.9, 42.96):
        m.floor("yellow", x, 20.99, 0.021, 0.107, 13.98)
    edge(m, 35.8, 21, 15.6, 14, "yellow")
    for y in (18.8, 23.14):
        m.floor("yellow", 35.8, y, 0.021, 15.58, 0.105)
    for x in (30.25, 35.8, 41.35):
        for j in (-1, 1):
            m.floor("line", x + 2.38 * j, 31.18, 0.015, 0.112, 4.76)
    # Floor stripes mark the approach, with no physical bump across the gate.
    for i in range(17):
        m.floor(
            "yellow" if i % 2 == 0 else "charcoal", 30.5 + 0.435 * i, -5.46, 0.021, 0.435, 0.427
        )
    for x in (55.1, 58.25, 61.4, 64.55):
        m.floor("line", x, 5.35, 0.016, 0.104, 6.65)
    m.floor("line", 59.825, 2.06, 0.016, 9.57, 0.11)
    # A segmented clear circle, heading chevron and parking bay. No spawned vehicles.
    m.post("pad", 0, 0, 0.002, 0.014, 3.7, 80)
    for i in range(72):
        if i % 12 > 8:
            continue
        a = i * pi / 36
        b = a + pi / 36
        m.face(
            "line",
            [
                (r * cos(t), r * sin(t), 0.024)
                for r, t in [(2.89, a), (3.11, a), (3.11, b), (2.89, b)]
            ],
        )
    m.face("line", [(-0.44, 2.39, 0.024), (0.44, 2.39, 0.024), (0, 2.77, 0.024)])
    for x in (-0.61, 0.61):
        m.floor("line", x, 0, 0.024, 0.26, 1.79)
    m.floor("line", 0, 0, 0.024, 1.13, 0.24)
    edge(m, 5.2, 0, 2.56, 3.32, "line", 1.6)
    m.face("yellow", [(4.82, 1.91, 0.016), (5.58, 1.91, 0.016), (5.2, 2.55, 0.016)])
    edge(m, 0.91, 0, 13.82, 9.0, "line", 3.45)
    return m


def barriers():
    m = Mesh()
    # Guardrails are individual bars with separate collision strips, keeping the openings clear.
    railing(m, -4.16, 4.36, 0, 2.86)
    railing(m, 7.85, -2.59, 0, 2.42, pi / 2)
    railing(m, 7.85, 2.59, 0, 2.42, pi / 2)
    for x in (28.1, 43.5):
        for y in (14.01, 18.8, 23.14, 27.94):
            bollard(m, x, y)
    for x in (34.9, 39.0):
        bollard(m, x, 14.02)
    for x in (28.32, 42.81):
        railing(m, x, 27.97, 0, 1.08)
    return m


def fence():
    m = Mesh()

    def side(x, y, xx, yy):
        dist = hypot(xx - x, yy - y)
        n = ceil(dist / 4.1)
        a = atan2(yy - y, xx - x)

        def at(t):
            return (x + (xx - x) * t, y + (yy - y) * t)

        for j in range(n + 1):
            u, v = at(j / n)
            m.box("plinth", u, v, 1.025, 0.27, 0.29, 2.05, a)
            m.box("pearl", u, v, 2.10, 0.37, 0.4, 0.11, a)
        cx, cy = at(0.5)
        m.box("plinth", cx, cy, 0.345, dist, 0.18, 0.69, a)
        m.box("silver", cx, cy, 0.709, dist, 0.21, 0.055, a)
        for h in (0.86, 1.37, 1.942):
            m.box("trim", cx, cy, h, dist, 0.072, 0.062, a)
        # Preserve the real spacing between bars via a single shared static triangle mesh.
        for j in range(n * 11):
            u, v = at((j + 0.5) / (n * 11))
            m.box("trim", u, v, 1.328, 0.033, 0.03, 1.24, a)

    for start, end in [
        ((-14, -6), (29.3, -6)),
        ((38.7, -6), (39.35, -6)),
        ((44.65, -6), (66, -6)),
        ((-14, -6), (-14, 60)),
        ((66, -6), (66, 60)),
        ((-14, 60), (66, 60)),
    ]:
        side(*start, *end)
    for x in (29.35, 38.65):
        m.box("stucco", x, -6, 1.39, 0.52, 0.52, 2.78)
        m.box("silver", x, -6, 2.84, 0.62, 0.62, 0.135)
        m.box("light", x, -6.28, 2.46, 0.24, 0.13, 0.3)
    m.box("trim", 26.85, -6.22, 1.04, 4.4, 0.075, 0.10)
    m.use_visual_collision()
    return m


def foliage(m, x, y, z, r, h, rng, n=7):
    """Asymmetric faceted leaf volume. All rings wind CCW in the horizontal plane."""
    rings = []
    angle = rng.random() * pi
    for j, (elev, scale) in enumerate([(-0.48, 0.48), (-0.12, 1), (0.22, 0.90), (0.48, 0.37)]):
        ring = []
        for i in range(n):
            t = angle + 2 * pi * i / n
            a = r * scale * rng.uniform(0.82, 1.12)
            ring.append(
                (x + cos(t) * a, y + sin(t) * a, z + h * (elev + rng.uniform(-0.044, 0.044)))
            )
        rings.append(ring)
    for j in range(3):
        colors = [["forest", "leaf", "forest"], ["leaf", "leaf", "moss"], ["leaf", "moss", "lime"]][
            j
        ]
        for i in range(n):
            p, q, b, a = rings[j][i - 1], rings[j][i], rings[j + 1][i], rings[j + 1][i - 1]
            m.face(rng.choice(colors), [p, q, b])
            m.face(rng.choice(colors), [p, b, a])
    for ring, col in [(rings[-1], "moss"), (rings[0][::-1], "forest")]:
        for j in range(n - 2):
            m.face(col, [ring[0], ring[j + 1], ring[j + 2]])


def garden():
    m = Mesh()
    rng = Random(206)

    def hedge(x, y, length, a=0):
        m.box("silver", x, y, 0.111, length + 0.22, 1.22, 0.222, a)
        m.box("soil", x, y, 0.231, length, 1.01, 0.052, a)
        n = ceil(length / 1.1)
        for j in range(n):
            u, v, _ = rotate(((j + 0.5 - n * 0.5) * length / n, rng.uniform(-0.095, 0.095), 0), a)
            height = rng.uniform(0.61, 0.91)
            foliage(m, x + u, y + v, 0.6, 0.6, height, rng, 6)

    for x in (-6.5, 11.5):
        hedge(x, 9.67, 7.86)
    for y in (23, 34.33):
        hedge(53.22, y, 7.46, pi / 2)
    for x in (-7.04, 3.06, 13.0, 22.37, 46.71, 58.7):
        hedge(x, -7.23, 8.65)
    for x in (13.53, 33.6, 53.7):
        hedge(x, 59.15, 7.3)
    m.use_visual_collision()
    return m


def tree():
    m = Mesh()
    rng = Random(87)
    m.post("bark", 0, 0, -0.02, 3.79, 0.21, 9, top=0.097)
    for i in range(5):
        t = i * 2.0 * pi / 5
        dx, dy = cos(t), sin(t)
        m.tube(
            "bark",
            (0, 0, 1.56 + i * 0.225),
            (dx * 1.29, dy * 1.29, 3.23 + i * 0.24),
            0.112,
            7,
            0.046,
        )
        foliage(m, 1.1 * dx, 1.1 * dy, 3.72 + i * 0.16, 1.28, 2.68, rng)
    foliage(m, 0, 0, 5.28, 1.56, 2.81, rng, 9)
    # The same 480-face mesh is referenced by every static roadside tree.
    m.use_visual_collision()
    return m


def populate(park):
    park.add("guardrails", barriers(), "Yellow rails and safety posts")
    park.add("fence", fence(), "Masonry and steel perimeter")
    park.add("planting", garden(), "Raised planters and shrubs")
    light = streetlight()
    for i, (x, y, a) in enumerate(
        [
            (-8.4, 0.78, 0),
            (17.87, 9.34, pi),
            (26.31, 28.7, 0),
            (26, 49, pi),
            (19.6, 59, 0),
            (49.2, 59, pi),
            (53.3, 42, pi),
            (45.1, -4.1, pi),
            (64.3, 8.7, pi),
        ]
    ):
        park.add("light", light, "LED street light", x, y, 0, a, f"lamp_{i:02d}")
    tree_mesh = tree()
    line = [(i + 1.5 * sin(i * 0.8), 65 + 2.2 * sin(i)) for i in range(-40, 102, 8)]
    far = [(i + 2 * cos(i), 77 + 6 * cos(i * 1.83)) for i in range(-38, 95, 6)]
    edge_trees = [(i + 2.3 * cos(1.3 * j), j) for i in (-19, 72) for j in range(-3, 60, 9)]
    for i, (x, y) in enumerate(
        line + far + edge_trees + [(-9, -7.3), (12.24, -7.35), (49.5, -7.46), (63.25, -7.26)]
    ):
        park.add(
            "tree", tree_mesh, "Broadleaf tree", x, y, 0, (i * 1.61) % (2 * pi), f"tree_{i:02d}"
        )
