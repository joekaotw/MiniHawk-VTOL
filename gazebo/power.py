"""MH03 free-body generator. Estimated values in kg, m, s, rad, A, V."""
import argparse
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np

from bench import add, build

ROOT = Path("/tmp/minihawk03")
# Each uniform box has a mass, local centre and full dimensions.
BODY = [
    (0.50, (-.020, 0, 0), (.16, .76, .018)),     # wing
    (0.16, (.080, 0, 0), (.08, .035, .032)),     # battery
    (0.28, (.042, 0, 0), (.22, .07, .06)),       # fuselage and equipment
    (0.03, (-.170, 0, .020), (.03, .03, .02)),   # rear stator
]
# Magnitudes for channels M1, M2 and M4. The left rotor spins in reverse.
MOTORS = {"m1": (1, 1e-6, .010), "m2": (-1, 1e-6, .010), "m4": (1, 1.5e-6, .012)}
PACK = {"capacity_ah": 1.4, "resistance": .055, "efficiency": .78}


def properties(boxes):
    mass = sum(m for m, _, _ in boxes)
    center = sum(m * np.array(p) for m, p, _ in boxes) / mass
    inertia = np.zeros((3, 3))
    for m, p, size in boxes:
        r = np.array(p) - center
        s = np.square(size)
        inertia += m * (np.diag(s.sum() - s) / 12
                        + (r @ r) * np.eye(3) - np.outer(r, r))
    return mass, center, inertia


def mass_model(model):
    assembled = []
    origins = {"body": np.zeros(3)}
    for link in model.findall("link"):
        name = link.get("name")
        if name == "body":
            boxes = BODY
        else:
            pose = link.find("pose")
            origins[name] = origins[pose.get("relative_to")] + np.fromstring(pose.text, sep=" ")[:3]
            link.remove(link.find("inertial"))
            if name.startswith("TiltMount"):
                boxes = [(.04, (0, 0, 0), (.03, .03, .03))]
            elif name.startswith("Elevon"):
                boxes = [(.01, (-.025, 0, 0), (.05, .24, .005))]
            else:
                boxes = [(.01, (0, 0, 0), (.01, .01, .01))]
        assembled.extend((m, origins[name] + p, size) for m, p, size in boxes)
        m, c, tensor = properties(boxes)
        inertial = add(link, "inertial")
        add(inertial, "mass", m)
        add(inertial, "pose", " ".join(map(str, c)) + " 0 0 0")
        inertia = add(inertial, "inertia")
        for i, j in zip(*np.triu_indices(3)):
            add(inertia, "i" + "xyz"[i] + "xyz"[j], tensor[i, j])
    return properties(assembled)


def generate(folder, speed=(0, 0, 0), tilt=(0, 0), soc=1.0, dt=.001):
    if dt not in (.001, .0005):
        raise ValueError("Supported time steps are 1 and 0.5 ms")
    if len(speed) != 3 or len(tilt) != 2 or not 0 <= soc <= 1:
        raise ValueError("Expected M1/M2/M4, M5/M6 and charge fraction")
    if not all(0 <= n <= 2600 for n in speed) or not all(0 <= a <= 90 for a in tilt):
        raise ValueError("Speed must be 0..2600 rad/s and tilt 0..90 degrees")
    folder.mkdir(exist_ok=True, parents=True)
    scene = folder / "mh03.sdf"
    build(scene)
    tree = ET.parse(scene)
    world = tree.find("world")
    world.set("name", "mh03")
    world.find("gravity").text = "0 0 -9.80665"
    physics = add(world, "physics", name="test", type="ignored")
    add(physics, "max_step_size", dt)
    add(physics, "real_time_factor", 0)
    model = world.find("model")
    model.remove(model.find("joint[@name='fixture']"))
    model.find("pose").text = "0 0 20 0 0 0"
    props = mass_model(model)
    for plugin in model.findall("plugin"):
        ch = plugin.findtext("joint_name")
        if ch in MOTORS:
            model.remove(plugin)
            continue
        plugin.find("topic").text = plugin.findtext("topic").replace("mh02", "mh03")
        if ch in ("m5", "m6"):
            add(plugin, "initial_position", np.deg2rad(tilt[int(ch[1])-5]))
            model.find(f"joint[@name='{ch}']/axis/limit/effort").text = "0.4"
            for key, val in dict(p_gain=1.8, d_gain=.012, cmd_min=-.4, cmd_max=.4).items():
                plugin.find(key).text = str(val)
    power = add(model, "plugin", filename=str(ROOT / "libmh03.so"), name="mh::Power")
    add(power, "log", str((folder / "power.csv").resolve()))
    add(power, "soc", soc)
    for key, val in PACK.items():
        add(power, key, val)
    for (key, (sign, k, arm)), n in zip(MOTORS.items(), speed):
        add(power, key, f"{sign*n} {k} {arm}")
    ET.indent(tree)
    tree.write(scene, encoding="utf-8", xml_declaration=True)
    return props


def run(folder, **params):
    steps = round(.7 / params.get("dt", .001))
    if (folder / "power.csv").exists():
        raise FileExistsError("Choose a new --out directory for each run")
    props = generate(folder, **params)
    scene = str(folder / "mh03.sdf")
    subprocess.run(["gz", "sdf", "-k", scene], check=True, timeout=15)
    subprocess.run(["gz", "sim", "-s", "-r", "--iterations", str(steps), scene],
                   check=True, timeout=30, env={**os.environ, "GZ_PARTITION": f"mh03_{os.getpid()}"})
    data = np.genfromtxt(folder / "power.csv", delimiter=",", names=True)
    if len(data) != steps or not all(np.isfinite(data[k]).all() for k in data.dtype.names):
        raise RuntimeError("Incomplete or nonfinite Gazebo output")
    return props, data


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--speed", nargs=3, type=float, default=(0, 0, 0))
    parser.add_argument("--tilt", nargs=2, type=float, default=(0, 0))
    parser.add_argument("--dt", type=float, default=.001)
    parser.add_argument("--soc", type=float, default=1)
    parser.add_argument("--out", type=Path, default=ROOT / "manual")
    args = parser.parse_args()
    props, log = run(args.out, speed=args.speed, tilt=args.tilt, soc=args.soc, dt=args.dt)
    print("Neutral kg, CG (m), inertia (kg m^2)", props)
    print(log.dtype.names, log[-1])
