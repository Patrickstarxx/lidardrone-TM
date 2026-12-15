"""Small, deterministic low-poly mesh and SDF writer. Right handed, metres, Z up."""

from math import cos, pi, sin, sqrt
from xml.etree import ElementTree as ET

VERSION = "1.1"
TILE = 256
# This ordering also defines the UV atlas. Names may be used directly as materials.
COLORS = {
    "paper": "#eef1ef",
    "pearl": "#d6dbdf",
    "steel": "#8993a0",
    "silver": "#bbc3c9",
    "trim": "#536373",
    "charcoal": "#333b46",
    "rubber": "#212631",
    "black": "#121820",
    "amber": "#ffc126",
    "gold": "#dfa327",
    "red": "#b94838",
    "tail": "#f14a39",
    "blue": "#335e96",
    "navy": "#224468",
    "aqua": "#3e879b",
    "sky": "#9abccc",
    "wood": "#c99359",
    "timber": "#e4b675",
    "kraft": "#b98553",
    "parcel": "#d5ac77",
    "tape": "#f1d3a1",
    "light": "#fff6da",
    "glass": "#354e60",
    "glint": "#66879a",
    "leaf": "#61823e",
    "forest": "#3a5c35",
    "moss": "#809847",
    "lime": "#849c4a",
    "bark": "#735438",
    "soil": "#72553a",
    "grass": "#778750",
    "meadow": "#9aa35d",
    "slab": "#b1afa9",
    "asphalt": "#535760",
    "plinth": "#aaa9a5",
    "stucco": "#cacdce",
    "wall": "#9da7b4",
    "roof": "#77889f",
    "shutter": "#929da4",
    "deck": "#909da9",
    "windows": "#3c576d",
    "office": "#547183",
    "grille": "#303d4d",
    "fan": "#44505e",
    "tread": "#2d323b",
    "hazard": "#f7ba28",
    "package": "#d3a773",
    "door": "#57687a",
    "A1": "#21466e",
    "A2": "#21466e",
    "D3": "#245d6e",
    "IP": "#21466e",
    "line": "#f1ede1",
    "yellow": "#f3bd36",
    "pad": "#385faf",
    "brick": "#974b3c",
    "ocean": "#345c86",
    "chalk": "#c8cbce",
    "orange": "#ee811d",
    "green": "#4d836d",
    "truck": "#e4e7e9",
    "corrugation": "#b5bdc6",
    "vent": "#727d8c",
    "tile": "#bdc1c5",
}
TILES = {name: (i % 8, i // 8) for i, name in enumerate(COLORS)}
assert len(TILES) == 64


def fmt(x):
    return "0" if abs(x) < 0.0000005 else f"{x:.6f}".rstrip("0").rstrip(".")


def numbers(x):
    return " ".join(fmt(v) for v in x)


def unit(a):
    d = sqrt(sum(v * v for v in a))
    if d < 1e-9:
        raise ValueError("Degenerate edge")
    return tuple(v / d for v in a)


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def basis(p, u, v, w, i, j, k):
    return tuple(q + i * a + j * b + k * c for q, a, b, c in zip(p, u, v, w))


def axes(p, q):
    w = unit(sub(q, p))
    u = unit(cross((0, 0, 1) if abs(w[2]) < 0.995 else (0, 1, 0), w))
    return u, cross(w, u), w


def rotate(pt, angle):
    x, y, z = pt
    return x * cos(angle) - y * sin(angle), x * sin(angle) + y * cos(angle), z


class Mesh:
    """Indexed, flat-shaded triangle soup with one shared texture per model."""

    def __init__(self):
        self.data = [{}, {}, {}]
        self.indices = []
        self.shapes = []
        self.shadow = True

    def face(self, mat, points, uv=None):
        vec = unit(cross(sub(points[1], points[0]), sub(points[2], points[0])))
        if uv is None:
            uv = (
                [(0, 0), (1, 0), (1, 1), (0, 1)] if len(points) == 4 else [(0, 0), (1, 0), (0.5, 1)]
            )
        if len(points) != len(uv):
            raise ValueError(mat)
        i, j = TILES[mat]
        n = self.data[1].setdefault(numbers(vec), len(self.data[1]))
        verts = []
        for p, (s, t) in zip(points, uv):
            # Leave an 8px guard band for mipmap filtering.
            uvs = numbers(((i + 0.03125 + 0.9375 * s) / 8, 1 - (j + 0.96875 - 0.9375 * t) / 8))
            vi = self.data[0].setdefault(numbers(p), len(self.data[0]))
            ti = self.data[2].setdefault(uvs, len(self.data[2]))
            verts.append(f"{vi} {n} {ti}")
        for k in range(1, len(verts) - 1):
            self.indices.extend((verts[0], verts[k], verts[k + 1]))

    def cuboid(self, mat, p, dims, u, v, w):
        a, b, c = (x * 0.5 for x in dims)
        if min(a, b, c) <= 0:
            raise ValueError((mat, dims))
        vertices = [basis(p, u, v, w, i, j, k) for k in (-c, c) for j in (-b, b) for i in (-a, a)]
        for face in (
            (0, 2, 3, 1),
            (4, 5, 7, 6),
            (0, 1, 5, 4),
            (1, 3, 7, 5),
            (3, 2, 6, 7),
            (2, 0, 4, 6),
        ):
            self.face(mat, [vertices[i] for i in face])

    def box(self, mat, x, y, z, a, b, c, yaw=0, hit=False, pitch=0):
        u = rotate((cos(pitch), 0, -sin(pitch)), yaw)
        v = rotate((0, 1, 0), yaw)
        self.cuboid(mat, (x, y, z), (a, b, c), u, v, cross(u, v))
        if hit:
            self.hit(x, y, z, a, b, c, yaw, pitch)

    def hit(self, x, y, z, a, b, c, yaw=0, pitch=0):
        self.shapes.append(("box", (x, y, z, 0, pitch, yaw), (a, b, c)))

    def use_visual_collision(self):
        """Reuse this static asset's DAE for open, irregular silhouettes."""
        if self.shapes:
            raise ValueError("Avoid duplicate contacts with primitive colliders")
        self.shapes.append(("mesh", (0, 0, 0, 0, 0, 0), ()))

    def cylinder_hit(self, x, y, z, r, h, pitch=0, yaw=0):
        self.shapes.append(("cylinder", (x, y, z, 0, pitch, yaw), (r, h)))

    def beam(self, mat, p, q, width, depth=None):
        u, v, w = axes(p, q)
        center = tuple((x + y) / 2 for x, y in zip(p, q))
        self.cuboid(
            mat, center, (width, depth or width, sqrt(sum(x * x for x in sub(p, q)))), u, v, w
        )

    def tube(self, mat, p, q, r, N=12, end_r=None, caps=True):
        u, v, w = axes(p, q)
        if end_r is None:
            end_r = r
        a, b = [], []
        for n in range(N):
            c, s = cos(2 * pi * n / N), sin(2 * pi * n / N)
            a.append(basis(p, u, v, w, r * c, r * s, 0))
            b.append(basis(q, u, v, w, end_r * c, end_r * s, 0))
        for i in range(N):
            j = (i + 1) % N
            self.face(mat, [a[i], a[j], b[j], b[i]])
        if caps:
            tex = [
                (0.5 + 0.5 * cos(2 * pi * n / N), 0.5 + 0.5 * sin(2 * pi * n / N)) for n in range(N)
            ]
            self.face(mat, b, tex)
            self.face(mat, a[::-1], tex[::-1])

    def post(self, mat, x, y, z0, z1, r, N=12, hit=False, top=None):
        self.tube(mat, (x, y, z0), (x, y, z1), r, N, top)
        if hit:
            self.cylinder_hit(x, y, (z0 + z1) * 0.5, r, z1 - z0)

    def floor(self, mat, x, y, z, a, b, yaw=0):
        v = [
            rotate((i * a / 2, j * b / 2, 0), yaw) for i, j in [(-1, -1), (1, -1), (1, 1), (-1, 1)]
        ]
        self.face(mat, [(x + i, y + j, z) for i, j, _ in v])

    def panel(self, mat, x, y, z, a, b, yaw=0):
        """Vertical single-sided decal, facing -Y when yaw=0."""
        v = [
            rotate((i * a / 2, 0, j * b / 2), yaw) for i, j in [(-1, -1), (1, -1), (1, 1), (-1, 1)]
        ]
        self.face(mat, [(x + i, y + j, z + k) for i, j, k in v])

    def write_dae(self, path):
        texture = "atlas.png"
        lines = [
            """<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
<asset><contributor><authoring_tool>TM Industrial Park 1.0</authoring_tool></contributor>
<created>2026-12-14T00:00:00Z</created><modified>2026-12-14T00:00:00Z</modified>
<unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
<library_images><image id="atlas"><init_from>"""
            + texture
            + """</init_from></image></library_images>
<library_effects><effect id="paint-fx"><profile_COMMON>
<newparam sid="surface"><surface type="2D"><init_from>atlas</init_from></surface></newparam>
<newparam sid="sampler"><sampler2D><source>surface</source></sampler2D></newparam>
<technique sid="common"><phong>
<emission><color>0 0 0 1</color></emission><ambient><color>1 1 1 1</color></ambient>
<diffuse><texture texture="sampler" texcoord="UVSET0"/></diffuse>
<specular><color>0.025 0.025 0.025 1</color></specular><shininess><float>8</float></shininess>
</phong></technique></profile_COMMON></effect></library_effects>
<library_materials><material id="paint"><instance_effect url="#paint-fx"/></material></library_materials>
<library_geometries><geometry id="mesh" name="mesh"><mesh>"""
        ]
        for label, axes, data in zip(["pos", "norm", "uv"], ["XYZ", "XYZ", "ST"], self.data):
            params = "".join(f'<param name="{x}" type="float"/>' for x in axes)
            lines.append(
                f'<source id="{label}"><float_array id="{label}-array" count="{len(data) * len(axes)}">'
            )
            lines.append(" ".join(data))
            lines.append(
                f'</float_array><technique_common><accessor source="#{label}-array" count="{len(data)}" stride="{len(axes)}">{params}</accessor></technique_common></source>'
            )
        lines.append(f'''<vertices id="verts"><input semantic="POSITION" source="#pos"/></vertices>
<triangles material="skin" count="{len(self.indices) // 3}">
<input semantic="VERTEX" source="#verts" offset="0"/><input semantic="NORMAL" source="#norm" offset="1"/>
<input semantic="TEXCOORD" source="#uv" offset="2" set="0"/><p>''')
        lines.append(" ".join(self.indices))
        lines.append("""</p></triangles></mesh></geometry></library_geometries>
<library_visual_scenes><visual_scene id="scene"><node id="part" name="part"><instance_geometry url="#mesh">
<bind_material><technique_common><instance_material symbol="skin" target="#paint">
<bind_vertex_input semantic="UVSET0" input_semantic="TEXCOORD" input_set="0"/>
</instance_material></technique_common></bind_material></instance_geometry></node></visual_scene></library_visual_scenes>
<scene><instance_visual_scene url="#scene"/></scene></COLLADA>""")
        path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    def save(self, models, name, title):
        folder = models / ("tm_ip_" + name)
        folder.mkdir(parents=True, exist_ok=True)
        shared = models / "tm_ip_site" / "meshes"
        shared.mkdir(parents=True, exist_ok=True)
        self.write_dae(shared / (name + ".dae"))
        config = ET.Element("model")
        child(config, "name", "TM Park / " + title)
        child(config, "version", VERSION)
        child(config, "sdf", "model.sdf", version="1.6")
        child(child(config, "author"), "name", "TM Industrial Park")
        child(config, "description", title + " | Original low-poly mesh, CC0-1.0")
        save_xml(config, folder / "model.config")
        sdf = ET.Element("sdf", version="1.6")
        model = child(sdf, "model", name="tm_ip_" + name)
        child(model, "static", "true")
        link = child(model, "link", name="body")
        visual = child(link, "visual", name="exterior")
        child(visual, "cast_shadows", str(self.shadow).lower())
        mesh = child(child(visual, "geometry"), "mesh")
        child(mesh, "uri", f"model://tm_ip_site/meshes/{name}.dae")
        for j, (kind, pose, dim) in enumerate(self.shapes):
            shape = child(link, "collision", name=f"c{j:03}")
            child(shape, "pose", numbers(pose))
            geom = child(child(shape, "geometry"), kind)
            if kind == "box":
                child(geom, "size", numbers(dim))
            elif kind == "mesh":
                child(geom, "uri", f"model://tm_ip_site/meshes/{name}.dae")
            elif kind == "cylinder":
                child(geom, "radius", fmt(dim[0]))
                child(geom, "length", fmt(dim[1]))
            else:
                raise ValueError(kind)
        save_xml(sdf, folder / "model.sdf")
        return len(self.indices) // 3, len(self.shapes)


def child(parent, tag, text=None, **attrs):
    el = ET.SubElement(parent, tag, attrib=attrs)
    if text is not None:
        el.text = str(text)
    return el


def save_xml(element, path):
    # Python 3.8 compatibility, deterministic indentation.
    def indent(node, depth=0):
        if not len(node):
            return
        node.text = "\n" + "  " * (depth + 1)
        for i, e in enumerate(node):
            indent(e, depth + 1)
            e.tail = "\n" + "  " * (depth + (i + 1 < len(node)))

    indent(element)
    path.write_text(
        '<?xml version="1.0"?>\n' + ET.tostring(element, encoding="unicode") + "\n",
        encoding="utf-8",
    )
