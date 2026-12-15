"""Industrial buildings, architectural elements and road furniture."""

from math import atan, cos, pi, sin

from mesh import Mesh


def bollard(m, x, y, h=1.12):
    m.box("trim", x, y, 0.035, 0.28, 0.28, 0.07)
    m.post("amber", x, y, 0.07, h, 0.093, 10)
    for t in (0.56, 0.82):
        m.post("charcoal", x, y, t * h, (t + 0.125) * h, 0.095, 10)
    m.cylinder_hit(x, y, h / 2, 0.0915, h)


def unit_ac(m, x, y, z, s=1):
    """Packaged condensing unit, z is bottom."""
    m.box("silver", x, y, z + 0.08 * s, 1.18 * s, 0.61 * s, 0.16 * s)
    m.box("pearl", x, y, z + 0.55 * s, 1.12 * s, 0.58 * s, 0.91 * s)
    m.box("paper", x, y, z + 1.02 * s, 1.15 * s, 0.62 * s, 0.055 * s)
    m.panel("fan", x - 0.1 * s, y - 0.293 * s, z + 0.55 * s, 0.82 * s, 0.82 * s)
    m.panel("vent", x + 0.39 * s, y - 0.294 * s, z + 0.55 * s, 0.105 * s, 0.72 * s)
    m.hit(x, y, z + 0.525 * s, 1.15 * s, 0.62 * s, 1.05 * s)


def window(m, x, y, z, w, h, side=False, office=False):
    # Full relief frame and mullions. Glass is intentionally opaque in a closed building.
    yaw = pi / 2 if side else 0
    dx, dy = sin(yaw), -cos(yaw)
    m.box("charcoal", x, y, z, w, 0.09, h, yaw, True)
    n = max(1, round(w / 3.7))
    for k in range(n):
        u = w * ((k + 0.5) / n - 0.5)
        m.panel(
            "office" if office else "windows",
            x + dx * 0.051 + u * cos(yaw),
            y + dy * 0.051 + u * sin(yaw),
            z,
            w / n - 0.075,
            h - 0.105,
            yaw,
        )
    m.box(
        "silver", x + dx * 0.036, y + dy * 0.036, z - h / 2 - 0.032, w + 0.12, 0.2, 0.064, yaw, True
    )


def rooflight(m, x, y, z, beta):
    for dz, mat, length, w, t in [
        (0.0, "silver", 2.65, 1.25, 0.085),
        (0.052, "sky", 2.46, 1.06, 0.065),
    ]:
        m.box(mat, x, y, z + dz, length, w, t, pitch=beta, hit=(dz == 0))
    m.box("paper", x, y, z + 0.105, 0.06, 1.1, 0.05, pitch=beta)


def turbine(m, x, y, z):
    m.post("trim", x, y, z, z + 0.19, 0.41)
    m.post("silver", x, y, z + 0.19, z + 0.41, 0.38)
    m.post("pearl", x, y, z + 0.41, z + 0.595, 0.44, 16, top=0.53)
    m.post("silver", x, y, z + 0.595, z + 0.8, 0.53, 16, top=0.39)
    m.post("pearl", x, y, z + 0.8, z + 0.88, 0.4, 16, top=0.15)
    for i in range(12):
        t = i * pi / 6
        m.beam(
            "trim",
            (x + 0.43 * cos(t), y + 0.43 * sin(t), z + 0.43),
            (x + 0.48 * cos(t + 0.26), y + 0.48 * sin(t + 0.26), z + 0.72),
            0.035,
            0.045,
        )
    m.cylinder_hit(x, y, z + 0.415, 0.5, 0.83)


def lamp(m, x, y, z, yaw=0):
    m.box("charcoal", x, y, z, 0.55, 0.3, 0.18, yaw)
    m.box("light", x + 0.06 * sin(yaw), y - 0.06 * cos(yaw), z - 0.04, 0.45, 0.24, 0.105, yaw)


def warehouse(label):
    m = Mesh()
    # 12 x 39, 7.4 eaves, 8.55 ridge. The two sloped roof colliders preserve the eave profile.
    m.box("plinth", 0, 0, 0.665, 12, 39, 1.33)
    m.box("steel", 0, 0, 4.335, 11.97, 38.97, 6.01)
    m.hit(0, 0, 3.675, 12, 39, 7.35)
    for s in (-1, 1):
        for i in range(6):
            x = (i - 2.5) * 2
            m.panel("wall", x, s * 19.5, 4.36, 2, 6.06, pi if s == 1 else 0)
        points = [(-6, s * 19.5, 7.34), (6, s * 19.5, 7.34), (0, s * 19.5, 8.49)]
        m.face("wall", points if s < 0 else points[::-1])
        for i in range(13):
            m.panel("wall", s * 6, (i - 6) * 3, 4.36, 3, 6.06, s * pi / 2)
        for i in range(14):
            m.box("silver", s * 6.011, (i - 6.5) * 3, 4.32, 0.07, 0.065, 6.03, hit=True)
        for t in (-1, 1):
            m.box("trim", s * 5.95, t * 19.48, 3.7, 0.19, 0.22, 7.4, hit=True)
            m.post("pearl", s * 5.82, t * 19.59, 0.08, 7.38, 0.088, 8)
            m.hit(s * 5.84, t * 19.56, 3.7, 0.18, 0.2, 7.4)
        beta = atan(1.15 / 6) * s
        m.box("roof", s * 3.04, 0, 7.94, 6.23, 39.58, 0.16, pitch=beta, hit=True)
        for i in range(12):
            y = (i - 5.5) * 3.28
            # A facing panel subdivides long sheets without stretching the standing seams.
            x = s * 3.04
            m.face(
                "roof",
                [
                    (x + u, y + v, 8.039 - s * u * 1.15 / 6)
                    for u, v in [(-3.05, -1.64), (3.05, -1.64), (3.05, 1.64), (-3.05, 1.64)]
                ],
            )
        for i in range(40):
            m.box("steel", s * 3.04, i - 19.5, 8.055, 6.19, 0.043, 0.046, pitch=beta)
        for i in range(6):
            rooflight(m, s * 3.26, (i - 2.5) * 6.06, 8.068, beta)
        m.box("trim", s * 6.078, 0, 7.35, 0.17, 39.65, 0.21, hit=True)
        for t in (-1, 1):
            m.box("silver", s * 3.04, t * 19.78, 7.94, 6.26, 0.08, 0.21, pitch=beta)
        # Leading edge of the gable, seen by horizontal rays near roof height.
        for t in (-1, 1):
            for j in range(4):
                h = (4 - j) * 0.254
                m.hit(s * (j + 0.5) * 1.5, t * 19.43, 7.35 + h / 2, 1.5, 0.14, h)
    m.box("silver", 0, 0, 8.62, 0.28, 39.61, 0.12)
    for y in (-13, 0, 13):
        turbine(m, 0, y, 8.61)
    window(m, -0.16, -19.545, 5.04, 9.25, 1.37)
    window(m, -3.42, -19.545, 0.86, 2.64, 0.78)
    lamp(m, 0, -19.63, 6.12)
    m.panel(label, -4.24, -19.53, 3.08, 1.6, 1.6)
    for x in (1.95, 3.2, 4.45):
        unit_ac(m, x, -19.82, 0.96, 0.95)
    for y in (-14.5, -5.0, 4.5, 14):
        m.box("charcoal", 6.046, y, 1.902, 0.094, 4.32, 3.804)
        m.hit(6.051, y, 1.902, 0.102, 4.32, 3.804)
        m.panel("shutter", 6.102, y, 1.88, 4.00, 3.64, pi / 2)
        m.box("navy", 6.123, y, 0.19, 0.06, 4.02, 0.19, hit=True)
        for t in (-1, 1):
            m.box("trim", 6.12, y + t * 2.08, 1.94, 0.19, 0.14, 3.88, hit=True)
            bollard(m, 6.35, y + t * 2.27)
            m.beam("trim", (6.04, y + t * 1.94, 3.49), (6.97, y + t * 1.94, 4.14), 0.075)
        m.box("silver", 6.55, y, 4.138, 1.18, 4.9, 0.145, hit=True, pitch=0.075)
        lamp(m, 6.12, y, 4.57, pi / 2)
        window(m, 6.055, y, 5.8, 4.1, 0.92, True)
    for y in (-10.05, 9.05):
        m.hit(6.03, y, 1.15, 0.06, 1.15, 2.3)
        m.panel("door", 6.06, y, 1.15, 1.15, 2.3, pi / 2)
    return m


def railing(m, x, y, z, length, yaw=0, h=1.02):
    n = max(1, round(length / 1.85))
    c, s = cos(yaw), sin(yaw)
    for j in range(n + 1):
        t = length * (j / n - 0.5)
        m.post("amber", x + c * t, y + s * t, z, z + h, 0.047, 8)
        m.cylinder_hit(x + c * t, y + s * t, z + h * 0.5, 0.0455, h)
    for dh in (h * 0.5, h):
        m.tube(
            "amber",
            (x - c * length * 0.5, y - s * length * 0.5, z + dh),
            (x + c * length * 0.5, y + s * length * 0.5, z + dh),
            0.05,
            8,
        )
        m.cylinder_hit(x, y, z + dh, 0.049, length, pi / 2, yaw)


def flat_roof(m, w, d, h):
    m.box("deck", 0, 0, h, w + 0.19, d + 0.19, 0.18, hit=True)
    for side in (-1, 1):
        m.box("silver", 0, side * d / 2, h + 0.23, w + 0.18, 0.18, 0.49, hit=True)
        m.box("silver", side * w / 2, 0, h + 0.23, 0.18, d, 0.49, hit=True)
    for s in (-1, 1):
        unit_ac(m, w * 0.245 * s, d * 0.13, h + 0.10, 1.72)
        unit_ac(m, w * 0.245 * s, d * 0.13 + 1.42, h + 0.10, 1.72)
        m.box("steel", w * 0.245 * s - 1.29, d * 0.13 + 0.73, h + 0.43, 0.47, 2.34, 0.64)
        m.box("silver", w * 0.245 * s - 0.74, d * 0.13 - 0.6, h + 0.47, 1.5, 0.36, 0.49)
    m.post("pearl", 0.6, -2, h + 0.09, h + 0.67, 0.35)
    m.post("trim", 0.6, -2, h + 0.67, h + 0.78, 0.41)


def depot():
    m = Mesh()
    m.box("wall", 0, 0, 4, 18, 14, 8)
    m.hit(0, -0.0075, 4, 18.03, 14.015, 8)
    for i in range(9):
        m.panel("wall", 2 * i - 8, -7.015, 4.0, 2, 7.93)
    for s in (-1, 1):
        for i in range(7):
            m.panel("wall", 9.015 * s, (i - 3) * 2, 4, 2, 7.94, s * pi / 2)
        m.box("trim", s * 8.93, -7.04, 4, 0.15, 0.14, 8, hit=True)
    flat_roof(m, 18, 14, 8.0)
    m.box("plinth", 0, -8.56, 0.60, 17.8, 3.12, 1.2, hit=True)
    m.box("trim", 0, -10.12, 1.13, 17.83, 0.12, 0.17)
    m.panel("hazard", 0, -10.19, 1.12, 17.8, 0.18)
    for i, x in enumerate((-5.55, 0, 5.55)):
        window(m, x, -7.07, 6.58, 2.53, 0.82)
        m.box("charcoal", x, -7.06, 3.15, 4.55, 0.14, 3.94, hit=True)
        m.panel("shutter", x, -7.14, 3.12, 4.2, 3.79)
        lamp(m, x, -7.22, 5.45)
        for s in (-1, 1):
            m.box("rubber", x + s * 1.87, -10.22, 0.697, 0.5, 0.26, 0.72, hit=True)
            m.box("navy", x + s * 2.28, -7.195, 3.05, 0.20, 0.28, 3.7, hit=True)
            m.post("amber", x + s * 2.36, -7.5, 1.20, 2.2, 0.09, 8, hit=True)
            m.beam("trim", (x + s * 2.26, -7, 4.7), (x + s * 2.26, -8.75, 5.75), 0.106)
    m.box("silver", 0, -8.18, 5.77, 17.78, 2.47, 0.175, hit=True)
    m.box("trim", 0, -9.393, 5.74, 17.86, 0.14, 0.2, hit=True)
    m.panel("D3", -7.99, -7.08, 6.68, 1.5, 1.5)
    for i in range(8):
        h = (8 - i) * 0.15
        m.box("plinth", 8.03, -10.27 - i * 0.30, h / 2, 1.51, 0.30, h, hit=True)
        m.box("yellow", 8.03, -10.4 - i * 0.30, h + 0.008, 1.5, 0.034, 0.016)
    railing(m, -8.77, -8.62, 1.2, 2.95, pi / 2)
    railing(m, 8.77, -8.62, 1.2, 2.95, pi / 2)
    for x in (7.31, 8.76):
        m.beam("amber", (x, -10.1, 2.2), (x, -12.5, 1.0), 0.085)
        m.hit(x, -11.30, 1.6, 2.69, 0.086, 0.086, pi / 2, -atan(0.5))
        for t in (0, 0.5, 1):
            m.post("amber", x, -10.1 - t * 2.4, 1.20 - 1.2 * t, 2.2 - 1.2 * t, 0.05, 8, hit=True)
    return m


def office():
    m = Mesh()
    m.box("stucco", 0, 0, 4.12, 11, 21, 8.24)
    m.hit(0, 0, 4.12, 11.04, 21.04, 8.24)
    for t in (-1, 1):
        for i in range(7):
            for j in range(4):
                m.panel("tile", 5.52 * t, (i - 3) * 3, 1.03 + 2.06 * j, 3, 2.06, t * pi / 2)
        for i in range(5):
            for j in range(4):
                m.panel(
                    "tile", (i - 2) * 2.2, 10.52 * t, 1.03 + 2.06 * j, 2.2, 2.06, pi if t > 0 else 0
                )
        for z in (2.15, 6.14):
            for k in range(4):
                y = (k - 1.5) * 5.16
                if t > 0:
                    window(m, t * 5.55, y, z, 4.35, 2.13, True, True)
                if t < 0:
                    m.box("charcoal", -5.55, y, z, 0.11, 4.35, 2.13, hit=True)
                    m.panel("office", -5.611, y, z, 4.24, 2.04, -pi / 2)
                    m.box("silver", -5.615, y, z - 1.07, 0.2, 4.48, 0.065, hit=True)
            if t > 0:
                window(m, 0, -10.57, z, 9.9, 2.17, office=True)
        for y in (-8.5, 8.5):
            m.post("silver", t * 5.61, y, 0.1, 8.43, 0.081, 8, hit=True)
    m.box("trim", 0, -10.68, 1.67, 3.86, 0.23, 3.34, hit=True)
    for x in (-0.85, 0.85):
        m.panel("glass", x, -10.806, 1.65, 1.58, 3.06)
        m.post("paper", x * 0.21, -10.89, 1.01, 1.77, 0.038, 8)
    m.box("trim", 0, -11.42, 3.46, 4.35, 1.82, 0.19, hit=True)
    m.box("silver", 0, -11.29, 0.09, 4.4, 1.65, 0.18, hit=True)
    m.panel("IP", 0, -10.58, 4.23, 1.15, 1.15)
    for x in (-4.1, 4.1):
        m.box("silver", x, -11.13, 0.36, 1.12, 1.12, 0.72, hit=True)
        m.post("forest", x, -11.13, 0.71, 1.18, 0.54, 9, top=0.69)
        m.post("leaf", x, -11.13, 1.18, 1.73, 0.68, 9, top=0.22)
        m.cylinder_hit(x, -11.13, 0.95, 0.585, 0.48)
        m.cylinder_hit(x, -11.13, 1.31, 0.55, 0.27)
        m.cylinder_hit(x, -11.13, 1.585, 0.32, 0.29)
    flat_roof(m, 11, 21, 8.24)
    return m


def gatehouse():
    m = Mesh()
    m.box("stucco", 0, 0, 1.72, 5.4, 4.9, 3.44, hit=True)
    m.box("plinth", 0, 0, 0.46, 5.46, 4.96, 0.92, hit=True)
    window(m, 0, -2.50, 1.91, 4.74, 1.52, office=True)
    m.box("charcoal", -2.72, 0.18, 1.91, 0.16, 3.85, 1.54, hit=True)
    m.panel("office", -2.805, 0.18, 1.91, 3.72, 1.45, -pi / 2)
    m.panel("door", 2.74, 0.4, 1.23, 1.35, 2.45, pi / 2)
    m.box("silver", 0, 0, 3.49, 6.05, 5.44, 0.32, hit=True)
    m.box("deck", 0, 0, 3.67, 5.64, 5.09, 0.08)
    for s in (-1, 1):
        m.box("pearl", 0, s * 2.59, 3.76, 5.99, 0.23, 0.34)
        m.box("pearl", s * 2.87, 0, 3.76, 0.23, 5.17, 0.34)
    lamp(m, 0, -2.53, 3.04)
    return m


def gate():
    m = Mesh()
    for s in (-1, 1):
        x = s * 4.55
        m.box("trim", x, 0, 0.091, 0.93, 0.82, 0.182, hit=True)
        m.box("amber", x, 0, 0.78, 0.62, 0.55, 1.56, hit=True)
        m.box("trim", x, 0, 1.58, 0.67, 0.61, 0.16, hit=True)
        m.box("paper", x, -0.29, 1.29, 0.28, 0.04, 0.22)
        m.box("green", x, -0.32, 1.29, 0.18, 0.03, 0.1)
    # The two arms park vertically, leaving the entire lane open, even above cab height.
    for s in (-1, 1):
        for j in range(9):
            m.box(
                "red" if j % 2 == 1 else "paper",
                s * 4.54,
                -0.37,
                1.49 + j * 0.47,
                0.145,
                0.105,
                0.47,
            )
        m.hit(s * 4.54, -0.37, 3.37, 0.15, 0.12, 4.23)
    return m


def streetlight():
    m = Mesh()
    m.post("navy", 0, 0, 0, 0.22, 0.235, 10)
    m.post("trim", 0, 0, 0.22, 1.6, 0.145, 10)
    m.post("silver", 0, 0, 1.60, 6.2, 0.091, 10, top=0.06)
    m.cylinder_hit(0, 0, 0.11, 0.23, 0.22)
    m.cylinder_hit(0, 0, 0.91, 0.142, 1.382)
    m.cylinder_hit(0, 0, 2.75, 0.081, 2.302)
    m.cylinder_hit(0, 0, 5.05, 0.066, 2.302)
    m.tube("silver", (0, 0, 6.16), (0.76, 0, 6.38), 0.068, 8)
    m.box("trim", 0.92, 0, 6.38, 0.79, 0.41, 0.137, hit=True)
    m.box("light", 0.93, 0, 6.30, 0.634, 0.36, 0.049)
    return m
