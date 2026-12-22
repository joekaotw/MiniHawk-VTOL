"""Simulated platform launch, FBWA forward flight and unpowered glide."""
import argparse
from pathlib import Path
import time
import xml.etree.ElementTree as ET

from mission import HERE, add, trial, world
from verify_wing import check


def setup(folder, rate, platform=True):
    world(folder)
    path = folder / "mh04.sdf"
    tree = ET.parse(path)
    w = tree.find("world")
    w.set("name", "mh05" if platform else "mh06")
    w.find("physics/max_step_size").text = str(1/rate)
    if platform:
        cliff(w)
    else:
        w.find("model[@name='floor']//size").text = "3000 3000 .10"
    model = w.find("model[@name='minihawk']")
    add(model.find("plugin"), "platform_launch", str(platform).lower())
    add(model.find("plugin"), "wing_log", str(folder / "wing.csv"))
    ET.indent(tree)
    tree.write(path)
    base = (HERE / "mh04.parm").read_text()
    base = base.replace("SIM_RATE_HZ 500", f"SIM_RATE_HZ {rate}")
    base = base.replace("SERVO3_FUNCTION 0", "SERVO3_FUNCTION 70")
    (folder / "fbwa.parm").write_text(base + """
PTCH_TRIM_DEG 0
PTCH_LIM_MAX_DEG 20
PTCH_LIM_MIN_DEG -25
MIXING_GAIN 0.5
SERVO7_MIN 1000
SERVO7_MAX 2000
SERVO8_MIN 1000
SERVO8_MAX 2000
SERVO7_TRIM 1560
SERVO8_TRIM 1560
""")


def cliff(w):
    ground = add(w, "model", name="valley")
    add(ground, "static", "true")
    base_link = add(ground, "link", name="valley_floor")
    surface = add(base_link, "collision", name="surface")
    add(surface, "pose", "250 0 -100.05 0 0 0")
    add(add(add(surface, "geometry"), "box"), "size", "1500 1500 .1")
    w.find("model[@name='floor']//size").text = "1 1 .10"


def fly(link, procs, folder):
    start = time.monotonic()
    tick = 0
    launch = None
    while time.monotonic() - start < 120:
        if any(p.poll() is not None for p in procs):
            raise RuntimeError("Simulator exited")
        msg = link.recv_match(blocking=True, timeout=.5)
        if not msg:
            continue
        if msg.get_type() == "STATUSTEXT":
            print(tick, msg.text)
        if msg.get_type() != "HEARTBEAT":
            continue
        tick += 1
        mode = msg.custom_mode
        armed = bool(msg.base_mode & 128)
        link.mav.heartbeat_send(6, 8, 0, 0, 0)
        if tick > 60:
            break
        if launch is not None and (not armed or mode != 5):
            raise RuntimeError("Lost FBWA or disarmed")
        if mode != 5 and tick >= 4:
            link.mav.set_mode_send(1, 1, 5)
        elif mode == 5 and not armed and tick >= 28 and tick % 3 == 1:
            link.mav.command_long_send(1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0, 0)
        elif armed and launch is None:
            launch = tick
        elapsed = tick-launch if launch else -1
        pitch = 1630 if 0 <= elapsed < 15 else (1450 if elapsed >= 15 else 1500)
        throttle = 1340 if 0 <= elapsed < 15 else 1000
        link.mav.rc_channels_override_send(1, 1, 1500, pitch, throttle, 1500,
                                           1500, 1500, 1500, 1500)
        print(tick, mode, armed, elapsed, pitch, throttle)
        if elapsed >= 27:
            return
    raise RuntimeError("FBWA timeout")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("--rate", type=int, choices=(500, 1000), default=500)
    args = parser.parse_args()
    folder = args.folder.resolve()
    trial(folder, setup=lambda path: setup(path, args.rate), control=fly, check=check, rate=args.rate,
          defaults=folder / "fbwa.parm")
