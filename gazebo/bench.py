"""Build a fixed, zero-gravity MH5 actuator fixture from MH01."""
import argparse
import math
from pathlib import Path
import time
from functools import lru_cache
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
WORLD = Path("/tmp/mh02.sdf")
LIMITS = {1: (0, 100), 2: (-100, 0), 4: (0, 100),
          5: (0, 90), 6: (0, 90), 7: (-15, 15), 8: (-15, 15)}


def command(channel, value):
    """Motor input in signed rad/s, servo input in degrees."""
    if channel not in LIMITS or not math.isfinite(value):
        raise ValueError("Unknown channel or nonfinite input")
    low, high = LIMITS[channel]
    if not low <= value <= high:
        raise ValueError(f"M{channel} outside [{low}, {high}]")
    target = math.radians(value) if channel >= 5 else value
    publish(channel, target)


@lru_cache(maxsize=1)
def publishers():
    from gz.transport13 import Node
    from gz.msgs10.double_pb2 import Double
    node = Node()
    return node, {ch: node.advertise(f"/mh02/m{ch}", Double) for ch in LIMITS}


def publish(channel, target):
    from gz.msgs10.double_pb2 import Double
    pub = publishers()[1][channel]
    deadline = time.monotonic() + 4
    while not pub.has_connections():
        if time.monotonic() >= deadline:
            raise TimeoutError(f"No Gazebo subscriber for M{channel}")
        time.sleep(0.02)
    msg = Double(data=target)
    msg.header.stamp.sec = int(time.time())
    for _ in range(4):
        if not pub.publish(msg):
            raise RuntimeError("Gazebo publish failed")
        time.sleep(0.04)


def add(node, tag, value=None, **attrs):
    item = ET.SubElement(node, tag, attrs)
    if value is not None:
        item.text = str(value)
    return item


def build(output=WORLD):
    tree = ET.parse(HERE / "mh01.sdf")
    world = tree.find("world")
    world.set("name", "mh02")
    world.remove(world.find("include"))
    add(world, "gravity", "0 0 0")
    model = add(world, "model", name="minihawk")
    add(model, "pose", "0 0 0.2 0 0 0")
    visuals = {v.get("name"): v for v in ET.parse(
        HERE / "minihawk/model.sdf").findall(".//visual")}
    add(model, "link", name="body").append(visuals["Airframe"])
    fixed = add(model, "joint", name="fixture", type="fixed")
    add(fixed, "parent", "world")
    add(fixed, "child", "body")

    def actuator(ch, part, parent, xyz, axis):
        name = f"m{ch}"
        link = add(model, "link", name=part)
        add(link, "pose", " ".join(map(str, xyz)) + " 0 0 0", relative_to=parent)
        # Small positive fixture inertias. No aerodynamic or propulsion forces.
        inertial = add(link, "inertial")
        add(inertial, "mass", 0.01)
        tensor = add(inertial, "inertia")
        for key in ("ixx", "iyy", "izz"):
            add(tensor, key, 0.00001)
        servo = ch >= 5
        if servo:
            visual = visuals[part]
            visual.find("pose").text = " ".join(str(-x) for x in xyz) + " 180 0 0"
            link.append(visual)
        else:
            visual = add(link, "visual", name="shaft_marker")
            size = "0.003 0.04 0.006" if ch != 4 else "0.04 0.006 0.003"
            add(add(add(visual, "geometry"), "box"), "size", size)
            add(add(visual, "material"), "diffuse", "0.9 0.15 0.05 1")
        joint = add(model, "joint", name=name, type="revolute")
        add(joint, "parent", parent)
        add(joint, "child", part)
        rotation = add(joint, "axis")
        add(rotation, "xyz", axis)
        if servo:
            limits = add(rotation, "limit")
            for tag, angle in zip(("lower", "upper"), LIMITS[ch]):
                add(limits, tag, math.radians(angle))
            add(limits, "effort", 0.01)
        kind = "JointPositionController" if servo else "JointController"
        lib = "joint-position-controller" if servo else "joint-controller"
        plugin = add(model, "plugin", filename=f"gz-sim-{lib}-system",
                     name=f"gz::sim::systems::{kind}")
        add(plugin, "joint_name", name)
        add(plugin, "topic", f"/mh02/{name}")
        if servo:
            add(plugin, "p_gain", 0.04)
            add(plugin, "i_gain", 0)
            add(plugin, "d_gain", 0.0013)
            add(plugin, "cmd_min", -0.01)
            add(plugin, "cmd_max", 0.01)

    for side, sign, tilt, motor, elevon in (("Left", 1, 5, 2, 7),
                                            ("Right", -1, 6, 1, 8)):
        mount = "TiltMount" + side
        actuator(tilt, mount, "body", (0.076, sign * 0.12, -0.008), "0 -1 0")
        actuator(motor, "Rotor" + side, mount, (0.025, 0, 0.006), "1 0 0")
        actuator(elevon, "Elevon" + side, "body", (-0.11, sign * 0.22, 0.001), "0 1 0")
    actuator(4, "RotorRear", "body", (-0.17, 0, 0.02), "0 0 1")
    state = add(model, "plugin", filename="gz-sim-joint-state-publisher-system",
                name="gz::sim::systems::JointStatePublisher")
    add(state, "topic", "/mh02/state")
    for ch in LIMITS:
        add(state, "joint_name", f"m{ch}")
    ET.indent(tree)
    tree.write(output, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("channel", type=int, nargs="?")
    parser.add_argument("value", type=float, nargs="?")
    args = parser.parse_args()
    if args.channel is None:
        build()
        print(WORLD)
    elif args.value is None:
        parser.error("Supply a motor speed or a servo angle")
    else:
        try:
            command(args.channel, args.value)
        except ValueError as exc:
            parser.error(str(exc))
