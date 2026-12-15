"""Build the shared albedo atlas from seeded noise and hand-drawn industrial details."""

from math import cos, pi, sin
from random import Random

import numpy as np
from mesh import COLORS, TILE, TILES
from PIL import Image, ImageColor, ImageDraw


def make_atlas(path):
    rng = np.random.default_rng(831)
    r = Random(101)
    atlas = Image.new("RGB", (TILE * 8, TILE * 8))
    y, x = np.indices((TILE, TILE))
    for name, col in COLORS.items():
        a = np.zeros((TILE, TILE), float)
        if name in (
            "slab",
            "plinth",
            "stucco",
            "deck",
            "asphalt",
            "grass",
            "meadow",
            "tile",
            "wood",
            "timber",
            "soil",
        ):
            a += rng.normal(
                0, {"asphalt": 10, "grass": 19, "meadow": 17, "slab": 6}.get(name, 3), size=a.shape
            )
            for n, amp in ((5, 4.7), (19, 3.2), (41, 2.5)):
                coarse = rng.normal(0, amp, (n, n)).astype("float32")
                a += np.asarray(
                    Image.fromarray(coarse).resize((256, 256), Image.Resampling.BICUBIC)
                )
        if name in ("wall", "roof", "shutter", "corrugation"):
            t = y if name in ("roof", "shutter") else x
            offset = (t - 8) % 15
            a += np.where(offset <= 1, -23, np.where(offset == 2, 15, 0)) + rng.normal(
                0, 1, a.shape
            )
        if name in ("wood", "timber"):
            a += 3.5 * np.sin(y * 0.7 + np.sin(x * 0.048) + np.sin(y * 0.4))
        if name in ("glass", "glint", "office", "windows"):
            a += (128 - y) * 0.18
        if name in ("grass", "meadow"):
            a += np.sin(x * 0.5 + y * 0.3) * 3
        if name in ("slab", "tile"):
            s = np.minimum(np.minimum(x, 255 - x), np.minimum(y, 255 - y))
            a += np.where(s <= 9, -27, np.where(s <= 11, 7, 0))
        if name in ("asphalt", "deck", "stucco", "slab"):
            a += (np.cos(x * 0.041) + np.cos(y * 0.021)) * 1.8
        tile = Image.fromarray(
            np.uint8(
                np.clip(np.array(ImageColor.getrgb(col))[None, None, :] + a[:, :, None], 0, 255)
            )
        )
        d = ImageDraw.Draw(tile)
        if name in ("windows", "office"):
            for i in range(4):
                xl = 9 + 60 * i
                d.rectangle(
                    (xl + 6, 155, xl + 55, 188), fill=r.choice(["#65747a", "#796a5e", "#64645d"])
                )
                d.rectangle((xl + 6, 146, xl + 60, 154), fill="#b99863")
                d.rectangle((xl + 4, 92, xl + 60, 99), fill="#d3c497")
                if name == "windows":
                    for y1 in (112, 176):
                        for j in range(3):
                            left = xl + 1 + j * 19
                            d.rectangle(
                                (left, y1 - r.randrange(5, 25), left + 16, y1),
                                fill=r.choice(["#ae8356", "#c0935c", "#a67c55"]),
                            )
                        d.line((xl + 1, y1 + 2, xl + 59, y1 + 2), fill="#cb854a", width=5)
                else:
                    d.rectangle((xl + 17, 110, xl + 44, 139), fill="#2e4050")
                    d.rectangle((xl + 26, 140, xl + 32, 149), fill="#2e4050")
                    d.ellipse((xl + 42, 122, xl + 55, 145), fill="#729460")
                d.rectangle((xl, 0, xl + 4, 255), fill="#263648")
            overlay = Image.new("RGBA", tile.size)
            glass = ImageDraw.Draw(overlay)
            glass.rectangle((0, 0, 255, 255), fill=(72, 101, 123, 62))
            for start in (26, 113, 201, 266):
                glass.polygon(
                    ((start, 0), (start + 21, 0), (start - 60, 256), (start - 81, 256)),
                    fill=(203, 226, 237, 26),
                )
            tile.paste(overlay, mask=overlay.getchannel("A"))
            d = ImageDraw.Draw(tile)
            for i in (8, 56, 199, 246):
                d.line((0, i, 255, i), fill="#263648", width=5)
        if name == "package":
            for i in (38, 189):
                d.rectangle((i, 0, i + 9, 255), fill="#f4d9a8")
            d.rectangle((53, 58, 125, 111), fill="#efece2")
            for i in range(57, 119, 4):
                d.line((i, 67, i, 95), fill="#454a51", width=r.randrange(1, 4))
            for i in (147, 165):
                d.polygon(
                    [
                        (i - 7, 185),
                        (i, 168),
                        (i + 7, 185),
                        (i + 3, 185),
                        (i + 3, 203),
                        (i - 3, 203),
                        (i - 3, 185),
                    ],
                    fill="#795537",
                )
        if name == "fan":
            for radius, clr in [(114, "#c2c8cd"), (108, "#313a48"), (101, "#1e2832")]:
                d.ellipse((128 - radius, 128 - radius, 128 + radius, 128 + radius), fill=clr)
            for k in range(6):
                theta = pi * k / 3
                d.polygon(
                    [
                        (128 + v * cos(theta + t), 128 + v * sin(theta + t))
                        for v, t in [
                            (13, 0),
                            (62, 0.17),
                            (96, 0.48),
                            (94, 0.8),
                            (60, 0.82),
                            (19, 0.4),
                        ]
                    ],
                    fill="#6f7984",
                )
            for radius in range(16, 108, 9):
                d.ellipse(
                    (128 - radius, 128 - radius, 128 + radius, 128 + radius),
                    outline="#9ba5aa",
                    width=2,
                )
            d.ellipse((110, 110, 146, 146), fill="#acb5bb")
        if name in ("grille", "vent"):
            for i in range(7, 254, 10):
                d.rectangle((0, i, 255, i + 3), fill="#25323e")
                d.line((0, i + 4, 255, i + 4), fill="#aeb7bd", width=2)
        if name == "hazard":
            for start in range(-320, 360, 60):
                d.polygon(
                    [(start, 0), (start + 29, 0), (start + 134, 256), (start + 105, 256)],
                    fill="#272a31",
                )
        if name == "tread":
            for i in range(-20, 275, 28):
                d.line((0, i, 127, i + 21, 255, i), fill="#181d24", width=10)
        if name in ("A1", "A2", "D3", "IP"):
            d.rounded_rectangle((13, 13, 242, 242), radius=12, outline="#dfe8ec", width=5)
            glyphs = {
                "A": [[(0, 1), (0.45, 0), (0.55, 0), (1, 1)], [(0.17, 0.65), (0.83, 0.65)]],
                "1": [[(0.13, 0.17), (0.53, 0), (0.53, 1)], [(0.16, 1), (0.9, 1)]],
                "2": [
                    [
                        (0.02, 0.12),
                        (0.2, 0),
                        (0.8, 0),
                        (0.96, 0.16),
                        (0.96, 0.39),
                        (0, 0.94),
                        (0, 1),
                        (1, 1),
                    ]
                ],
                "3": [
                    [
                        (0, 0.08),
                        (0.23, 0),
                        (0.76, 0),
                        (0.98, 0.12),
                        (0.98, 0.37),
                        (0.75, 0.5),
                        (0.28, 0.5),
                    ],
                    [(0.75, 0.5), (0.98, 0.61), (0.98, 0.86), (0.8, 1), (0.21, 1), (0, 0.92)],
                ],
                "D": [[(0, 1), (0, 0), (0.58, 0), (0.97, 0.18), (0.97, 0.82), (0.58, 1), (0, 1)]],
                "I": [[(0.1, 0), (0.9, 0)], [(0.5, 0), (0.5, 1)], [(0.1, 1), (0.9, 1)]],
                "P": [
                    [(0, 1), (0, 0), (0.74, 0), (0.97, 0.12), (0.97, 0.41), (0.74, 0.55), (0, 0.55)]
                ],
            }
            for k, c in enumerate(name):
                for stroke in glyphs[c]:
                    d.line(
                        [(43 + 98 * k + 71 * u, 66 + 124 * v) for u, v in stroke],
                        fill="#f5f7ed",
                        width=14,
                        joint="curve",
                    )
        if name == "door":
            d.rectangle((25, 21, 229, 121), fill="#344859", outline="#88949b", width=5)
            d.rectangle((198, 132, 210, 168), fill="#ccd3d7")
            for i in range(184, 215, 6):
                d.line((49, i, 202, i), fill="#334552", width=3)
        tx, ty = TILES[name]
        atlas.paste(tile, (TILE * tx, TILE * ty))
    path.parent.mkdir(parents=True, exist_ok=True)
    atlas.save(path, compress_level=9)
