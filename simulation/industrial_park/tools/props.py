"""Original static logistics meshes. No controllers, plugins, actors or joints."""

from math import cos, pi, sin

from mesh import Mesh


def container(color):
    m = Mesh()
    # Nominal 20 ft ISO proportions. Rails define the full 6.06 x 2.44 envelope.
    m.box(color, 0, 0, 1.295, 5.93, 2.317, 2.49)
    # Corrugations, corner rails and door bars have separate radial offsets.
    m.hit(0, 0, 1.295, 6.074, 2.404, 2.59)
    for z in (0.087, 2.498):
        m.hit(0, 0, z, 6.06, 2.44, 0.173)
    for j in (-1, 1):
        for z in (0.087, 2.498):
            m.box(color, 0, j * 1.155, z, 6.034, 0.13, 0.173)
            m.box(color, j * 2.972, 0, z, 0.11, 2.39, 0.16)
        for i in range(24):
            x = (i - 11.5) * 0.24
            # Folded corrugations rather than a flat side.
            a, b = j * 1.154, j * 1.208
            edges = [(x - 0.092, a), (x - 0.053, b), (x + 0.053, b), (x + 0.092, a)]
            if j > 0:
                edges.reverse()
            for (u, v), (s, t) in zip(edges, edges[1:]):
                m.face(color, [(u, v, 0.156), (s, t, 0.156), (s, t, 2.416), (u, v, 2.416)])
        m.box(color, j * 2.975, 0, 1.27, 0.045, 2.30, 2.34)
        for k in (-1, 1):
            m.box(color, 2.952 * j, k * 1.151, 1.295, 0.155, 0.14, 2.585, hit=True)
            for z in (0.09, 2.49):
                m.box("trim", j * 2.97, k * 1.166, z, 0.149, 0.143, 0.142)
                m.box("yellow", j * 2.979, k * 1.239, z, 0.073, 0.008, 0.07)
            m.box("charcoal", 3.002 * j, 0.568 * k, 1.29, 0.04, 1.145, 2.32)
            m.box(color, 3.021 * j, 0.568 * k, 1.29, 0.032, 1.101, 2.236)
            for a in (0.33, 0.85):
                m.post("silver", 3.072 * j, k * a, 0.18, 2.407, 0.03, 7, hit=True)
                for z in (0.3, 1.14, 2.28):
                    m.box("trim", 3.073 * j, k * a, z, 0.095, 0.077, 0.09)
                m.box("silver", 3.104 * j, k * (a - 0.076), 0.82, 0.033, 0.226, 0.047)
    for i in range(26):
        m.box(color, (i - 12.5) * 0.22, 0, 2.55, 0.108, 2.119, 0.041)
    m.panel("IP", -2.32, -1.215, 2.01, 0.55, 0.52)
    for j in range(3):
        m.panel("paper", 2.39, -1.217, 2.15 - 0.088 * j, 0.526 - 0.05 * j, 0.038)
    return m


def pallet(m, x=0, y=0, z=0):
    for i in (-1, 0, 1):
        m.box("wood", x, y + 0.435 * i, z + 0.013, 1.20, 0.13, 0.026)
        for j in (-1, 0, 1):
            m.box("timber", x + j * 0.523, y + i * 0.435, z + 0.067, 0.156, 0.126, 0.082)
        m.box("wood", x + i * 0.523, y, z + 0.118, 0.151, 0.993, 0.022)
    for i in range(7):
        m.box("timber" if i % 2 else "wood", x, y + (i - 3) * 0.147, z + 0.143, 1.20, 0.117, 0.028)


def cargo(loaded=True):
    m = Mesh()
    if not loaded:
        for k in range(5):
            pallet(m, z=k * 0.157)
        # Recesses between the pallet runners remain visible to CPU rays.
        m.use_visual_collision()
        return m
    pallet(m)
    # Kraft liner between the stacked boxes keeps the strapped load optically continuous.
    m.box("kraft", 0, 0, 0.732, 1.104, 0.882, 1.105)
    for i in range(3):
        for j in (-1, 1):
            for k in (-1, 1):
                m.box(
                    "package" if i != 1 else "parcel",
                    0.29 * j,
                    0.236 * k,
                    0.348 + i * 0.382,
                    0.569,
                    0.452,
                    0.372,
                )
    m.box("tape", 0, 0, 1.307, 1.126, 0.054, 0.009)
    for x in (-0.39, 0.39):
        for s in (-1, 1):
            m.box("navy", x, 0.473 * s, 0.73, 0.035, 0.02, 1.194, hit=True)
        m.box("navy", x, 0, 1.313, 0.035, 0.963, 0.018)
    m.hit(0, 0, 0.0785, 1.20, 1.0, 0.157)
    m.hit(0, 0, 0.7385, 1.149, 0.924, 1.163)
    return m


def wheel(m, center, axis, r, width, hub="silver", n=16):
    x, y, z = center

    def seg(d):
        return tuple(a + b * d for a, b in zip(center, axis))

    m.tube("rubber", seg(-width / 2), seg(width / 2), r, n)
    m.tube("charcoal", seg(width / 2), seg(width / 2 + 0.018), r * 0.84, n, r * 0.73)
    m.tube(hub, seg(width / 2 + 0.018), seg(width / 2 + 0.037), r * 0.56, n)
    m.tube("trim", seg(width / 2 + 0.037), seg(width / 2 + 0.053), r * 0.235, 10)
    for i in range(6):
        a = 2 * pi * i / 6
        dx, dy, dz = seg(width / 2 + 0.042)
        m.box(
            "charcoal",
            dx - axis[1] * r * 0.37 * cos(a),
            dy + axis[0] * r * 0.37 * cos(a),
            dz + r * 0.37 * sin(a),
            0.034,
            0.034,
            0.034,
        )
    # Preserve the curved silhouette and separately model the protruding wheel hub.
    yaw = 0 if axis[0] else pi / 2
    m.cylinder_hit(x, y, z, r, width, pi / 2, yaw)
    m.cylinder_hit(*seg(width / 2 + 0.0185), 0.56 * r, 0.037, pi / 2, yaw)


def forklift():
    m = Mesh()
    # Vehicle points along -X. Counterweight, battery, fenders and overhead frame.
    m.box("charcoal", 0.05, 0, 0.358, 2.21, 0.91, 0.356, hit=True)
    m.box("amber", 0.426, 0, 0.716, 1.47, 1.04, 0.635, hit=True)
    m.box("gold", 0.58, 0, 1.027, 1.08, 1.06, 0.15, hit=True)
    m.box("trim", 0.99, 0, 0.766, 0.5, 1.09, 0.286, hit=True)
    m.box("amber", 1.19, 0, 0.746, 0.289, 0.86, 0.594, hit=True)
    m.box("black", 1.337, 0, 0.695, 0.033, 0.59, 0.145)
    m.box("paper", 1.356, 0, 0.715, 0.036, 0.28, 0.090)
    for side in (-1, 1):
        y = side * 0.49
        wheel(m, (-0.704, y, 0.328), (0, side, 0), 0.328, 0.235, "gold")
        wheel(m, (0.88, y, 0.272), (0, side, 0), 0.272, 0.21, "gold")
        m.box("amber", -0.7, y, 0.72, 0.77, 0.29, 0.135, hit=True)
        m.box("trim", -0.08, y, 0.443, 0.46, 0.34, 0.078, hit=True)
        m.box("gold", -0.19, y, 0.615, 0.15, 0.24, 0.23, hit=True)
        m.box("tail", 1.229, side * 0.45, 0.944, 0.073, 0.104, 0.105)
        m.box("trim", -0.50, side * 0.50, 1.469, 0.087, 0.076, 1.50, hit=True)
        m.box("trim", 0.77, side * 0.5, 1.624, 0.087, 0.076, 1.198, hit=True)
        m.box("charcoal", 0.138, side * 0.5, 2.222, 1.464, 0.10, 0.105)
        m.box("light", -0.512, side * 0.42, 2.2, 0.124, 0.169, 0.102)
    m.box("trim", 0.134, 0, 2.258, 1.46, 1.066, 0.082, hit=True)
    for i in range(-3, 4):
        m.box("charcoal", 0.14, 0.13 * i, 2.32, 1.32, 0.041, 0.048)
    m.post("orange", 0.69, -0.36, 2.30, 2.45, 0.07, 10)
    m.box("rubber", 0.229, 0, 1.112, 0.574, 0.646, 0.14)
    m.box("rubber", 0.513, 0, 1.419, 0.154, 0.617, 0.568, pitch=0.125, hit=True)
    m.hit(0.229, 0, 1.112, 0.574, 0.646, 0.14)
    m.tube("charcoal", (-0.58, 0, 0.681), (-0.312, 0, 1.352), 0.05, 9)
    # Steering wheel ring, central boss, three spokes, operating levers.
    m.post("trim", -0.312, 0, 1.338, 1.384, 0.049, 9)

    def rim(k):
        a = 2 * pi * k / 15
        return (-0.312 + 0.178 * cos(a), 0.178 * sin(a), 1.370 - 0.036 * cos(a))

    for j in range(15):
        m.tube("rubber", rim(j), rim(j + 1), 0.016, 6, caps=False)
        if j % 5 == 0:
            m.beam("trim", (-0.312, 0, 1.365), rim(j), 0.019)
    for i in range(2):
        m.tube("trim", (-0.216, 0.369, 0.82), (-0.226 + 0.082 * i, 0.37, 1.33), 0.018, 7)
        m.post("orange", -0.226 + 0.082 * i, 0.37, 1.32, 1.377, 0.034, 7)
    for s in (-1, 1):
        m.panel("grille", 0.953, s * 0.549, 0.758, 0.394, 0.132, s * pi / 2)
        m.panel("IP", 0.228, s * 0.522, 0.787, 0.196, 0.196, s * pi / 2)
        m.box("rubber", 0.227, s * 0.324, 1.282, 0.329, 0.054, 0.069, hit=True)
        m.box("rubber", 0.374, s * 0.324, 1.221, 0.045, 0.054, 0.14, hit=True)
    # Duplex mast and twin fork tines. Collision is on the steel, not across the fork gap.
    for s in (-1, 1):
        m.box("charcoal", -1.034, s * 0.432, 1.115, 0.132, 0.11, 2.23, hit=True)
        m.box("silver", -1.116, s * 0.344, 1.122, 0.065, 0.052, 1.97, hit=True)
        m.box("charcoal", -1.162, s * 0.278, 0.462, 0.092, 0.107, 0.88, hit=True)
        m.box("trim", -1.732, s * 0.278, 0.072, 1.144, 0.118, 0.072, hit=True)
        m.post("steel", -1.04, s * 0.163, 0.27, 1.847, 0.045, 8, hit=True)
    for z in (0.39, 0.799, 2.137):
        m.box("charcoal", -1.07, 0, z, 0.122, 0.865, 0.086, hit=True)
    m.post("rubber", -1.063, 0, 0.203, 1.436, 0.086, 8, hit=True)
    m.post("steel", -1.063, 0, 1.436, 2.14, 0.051, 8, hit=True)
    return m


def pallet_jack():
    m = Mesh()
    for side in (-1, 1):
        m.box("amber", 0.31, 0.235 * side, 0.106, 1.23, 0.161, 0.125, hit=True)
        m.tube(
            "rubber",
            (0.761, 0.235 * side - 0.079, 0.064),
            (0.761, 0.235 * side + 0.079, 0.064),
            0.064,
            10,
        )
    m.box("gold", -0.39, 0, 0.21, 0.344, 0.636, 0.38, hit=True)
    m.post("charcoal", -0.51, 0, 0.248, 0.55, 0.093, 9)
    # Slight overlap at the grip pivot avoids a coplanar ray at the shoulder.
    m.cylinder_hit(-0.51, 0, 0.3995, 0.091, 0.303)
    m.cylinder_hit(-0.53, 0, 0.098, 0.098, 0.182, pi / 2, pi / 2)
    for side in (-1, 1):
        m.cylinder_hit(0.761, 0.235 * side, 0.064, 0.064, 0.158, pi / 2, pi / 2)
    m.tube("rubber", (-0.53, -0.091, 0.098), (-0.53, 0.091, 0.098), 0.098, 10)
    m.tube("rubber", (-0.53, 0, 0.52), (-0.696, 0, 1.16), 0.035, 8)
    m.cylinder_hit(-0.613, 0, 0.84, 0.034, 0.661, pitch=-0.254)
    for side in (-1, 1):
        m.tube("charcoal", (-0.696, 0, 1.152), (-0.726, 0.181 * side, 1.342), 0.03, 8)
    m.tube("charcoal", (-0.726, -0.195, 1.345), (-0.726, 0.195, 1.345), 0.034, 9)
    m.hit(-0.72, 0, 1.331, 0.072, 0.367, 0.076)
    return m


def truck():
    """Two-axle 7.60 m cab-over rigid truck, nose at -Y."""
    m = Mesh()
    m.box("charcoal", 0, 0.12, 0.765, 1.77, 7.04, 0.424, hit=True)
    m.box("silver", 0, 1.064, 1.036, 2.45, 5.39, 0.228)
    m.box("truck", 0, 1.064, 2.366, 2.395, 5.32, 2.486)
    m.hit(0, 1.064, 2.283, 2.455, 5.39, 2.688)
    for side in (-1, 1):
        for z in (1.154, 3.604):
            m.box("silver", 1.209 * side, 1.064, z, 0.068, 5.36, 0.087)
        for y in (-1.58, 3.725):
            m.box("steel", 1.208 * side, y, 2.37, 0.085, 0.095, 2.52, hit=True)
        for i in range(7):
            m.box("pearl", side * 1.201, -1.42 + i * 0.837, 2.363, 0.039, 0.036, 2.35)
        m.box("navy", side * 1.226, 1.02, 1.57, 0.031, 5.17, 0.253)
        m.box("aqua", side * 1.227, 0.989, 1.765, 0.032, 5.10, 0.089)
        m.panel("IP", 1.246 * side, 0.32, 2.648, 1.176, 1.176, side * pi / 2)
        for j in range(6):
            m.box("orange", 1.258 * side, -1.16 + j * 0.86, 1.14, 0.045, 0.127, 0.067)
        m.box("silver", side * 1.015, 0.097, 0.725, 0.201, 1.71, 0.438, hit=True)
        for y in (-2.66, 2.334):
            wheel(m, (side * 1.029, y, 0.446), (side, 0, 0), 0.446, 0.281, "silver", 20)
            m.box("rubber", side * 1.02, y + 0.48, 0.569, 0.278, 0.078, 0.476, hit=True)
        for z in (0.51, 0.78):
            m.box("silver", side * 1.151, 0.14, z, 0.071, 2.886, 0.084, hit=True)
        m.box("tail", side * 0.914, 3.791, 0.896, 0.411, 0.09, 0.183)
        m.post("trim", side * 0.849, 3.79, 1.237, 3.448, 0.036, 8, hit=True)
    m.box("charcoal", 0, 3.728, 2.344, 2.329, 0.058, 2.34)
    for x in (-0.579, 0.579):
        m.box("pearl", x, 3.772, 2.338, 1.12, 0.061, 2.30, hit=True)
        m.post("steel", x, 3.825, 1.25, 3.42, 0.026, 8, hit=True)
    m.box("steel", 0, 3.69, 0.508, 2.26, 0.15, 0.14, hit=True)
    # Cab and wraparound glazing. Slightly raked windshield, corner posts, wipers and mirrors.
    m.box("paper", 0, -2.734, 1.218, 2.26, 2.00, 0.854, hit=True)
    m.box("truck", 0, -2.633, 2.059, 2.18, 1.641, 1.281, hit=True)
    m.box("paper", 0, -2.619, 2.727, 2.239, 1.796, 0.166)
    m.box("pearl", 0, -2.374, 2.937, 1.246, 2.12, 0.356, pi / 2, pitch=-0.21)
    m.hit(0, -2.44, 2.903, 2.201, 1.52, 0.49)
    m.face(
        "glass",
        [
            (-1.028, -3.742, 1.599),
            (1.028, -3.742, 1.599),
            (0.951, -3.446, 2.59),
            (-0.951, -3.446, 2.59),
        ],
    )
    m.hit(0, -3.59, 2.095, 1.036, 2.039, 0.094, pi / 2, -1.28)
    for s in (-1, 1):
        m.beam("paper", (s * 1.066, -3.725, 1.531), (s * 0.998, -3.438, 2.689), 0.095)
        m.beam("charcoal", (s * 0.961, -3.822, 1.71), (s * 0.23, -3.692, 1.803), 0.027)
        m.box("navy", s * 1.085, -2.734, 2.093, 0.067, 1.232, 0.827)
        m.panel("glass", s * 1.13, -2.734, 2.095, 1.12, 0.719, s * pi / 2)
        m.box("rubber", s * 1.134, -2.161, 1.522, 0.069, 0.221, 0.072)
        m.box("orange", s * 1.147, -3.35, 1.405, 0.034, 0.14, 0.061)
        m.box("steel", s * 1.148, -2.703, 0.995, 0.089, 0.865, 0.078, hit=True)
        for j in (-1, 1):
            m.beam(
                "steel",
                (s * 1.148, -2.703 + j * 0.424, 0.995),
                (s * 1.148, -2.703 + j * 0.548, 0.678),
                0.066,
                0.078,
            )
        m.box("charcoal", s * 1.127, -2.066, 1.77, 0.042, 0.026, 1.59)
        m.box("silver", s * 1.126, -3.024, 1.21, 0.043, 0.496, 0.076)
        m.tube("trim", (s * 1.055, -3.137, 2.445), (s * 1.375, -3.41, 2.33), 0.027, 8)
        m.box("rubber", s * 1.358, -3.437, 2.169, 0.161, 0.151, 0.381, hit=True)
        m.box("black", s * 0.856, -3.751, 1.018, 0.481, 0.083, 0.315)
        m.box("light", s * 0.863, -3.797, 1.057, 0.348, 0.054, 0.169)
        m.box("orange", s * 1.045, -3.821, 1.074, 0.077, 0.037, 0.162)
    m.box("trim", 0, -3.754, 0.762, 2.32, 0.14, 0.238, hit=True)
    m.panel("grille", 0, -3.781, 1.216, 1.177, 0.489)
    m.box("silver", 0, -3.797, 1.278, 1.218, 0.046, 0.093)
    m.box("yellow", 0, -3.835, 0.774, 0.453, 0.037, 0.142)
    return m


def populate(park):
    add = park.add
    for key, title, y, col in [
        ("blue_container", "Blue", 16.48, "ocean"),
        ("red_container", "Oxide red", 20.92, "brick"),
        ("white_container", "White", 25.43, "chalk"),
    ]:
        add(key, container(col), title + " 20 ft shipping container", 33.4, y)
    add("forklift", forklift(), "Counterbalance forklift", 39.67, 23.78)
    add("truck", truck(), "Two-axle box truck", 50.83, 13.51)
    loaded, empty = cargo(), cargo(False)
    for i, (x, y, z) in enumerate(
        [
            (41.66, 19.57, 0),
            (41.69, 20.66, 0),
            (41.66, 19.57, 1.32),
            (30.09, 35.26, 1.2),
            (31.4, 35.26, 1.2),
            (40.81, 35.47, 1.2),
            (35.25, 35.28, 1.2),
            (36.57, 35.28, 1.2),
            (0.86, 18, 0),
        ]
    ):
        add("freight", loaded, "Strapped cartons on timber pallet", x, y, z, 0, f"freight_{i:02d}")
    for i, (x, y, z) in enumerate(
        [(41.72, 15.58, 0), (41.72, 16.66, 0), (41.72, 15.58, 0.785), (38.8, 35.3, 1.2)]
    ):
        add("pallets", empty, "Stack of five timber pallets", x, y, z, 0, f"pallets_{i:02d}")
    jack = pallet_jack()
    add("jack", jack, "Hand pallet truck", 38.56, 15.47, 0, -0.22, "jack_yard")
    add("jack", jack, "Hand pallet truck", 0.90, 16.22, 0, pi / 2, "jack_aisle")
