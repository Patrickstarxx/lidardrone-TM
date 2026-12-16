"""Build a private world from the exact r3 inputs used in deliver.YkzH65iX."""
import hashlib
import json
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

from .motion import LIMITS


def load_r3(root, filename, digest):
    data = (root / filename).read_bytes()
    if hashlib.sha256(data).hexdigest() != digest:
        raise RuntimeError("Expected the accepted r3 file: " + filename)
    return ET.fromstring(data)


def assemble(root):
    scene = load_r3(root, "stand.world", "4052bc9af28f1ecac630096079316ddce3ad5a720c7928fb65e532a3669e1e4a")
    robot = load_r3(root, "models/lite3/model.sdf",
                    "af395d5459b11dae94198a9047d1045cd1479539dc025587cc53cc8c3c6b8366").find("model")
    world = scene.find("world")
    include = world.find("include")
    if (world.findtext("physics/ode/solver/type") != "world" or
            float(world.findtext("physics/max_step_size")) != .001 or
            robot.findall(".//plugin") or robot.findtext("static") != "false" or
            include.findtext("uri") != "model://lite3"):
        raise RuntimeError("Unexpected simulator configuration")
    ET.SubElement(robot, "pose").text = include.findtext("pose")
    world.remove(include)
    plugin = ET.SubElement(robot, "plugin", name="lite3_motion", filename="libLite3Motion.so")
    cfg = dict(vx=LIMITS.vx, vy=LIMITS.vy, wz=LIMITS.wz, timeout_s=LIMITS.timeout_s,
               ramp_s=LIMITS.ramp_s, hold_s=LIMITS.hold_s,
               stopped_v_mps=LIMITS.stopped_v_mps, stopped_w_radps=LIMITS.stopped_w_radps)
    for key, value in cfg.items():
        ET.SubElement(plugin, key).text = str(value)
    world.append(robot)
    ET.ElementTree(scene).write("motion.world", encoding="utf-8", xml_declaration=True)
    Path("settings.json").write_text(json.dumps(cfg, indent=2) + "\n")


if __name__ == "__main__":
    assemble(Path(sys.argv[1]))
