"""Local MiniHawk ArduPlane SITL trial. Never connects to hardware."""
import argparse
import hashlib
import json
from verify_flight import verify
import os
from pathlib import Path
import subprocess as sp
import time
import xml.etree.ElementTree as ET

from pymavlink import mavutil
from power import generate, add

HERE = Path(__file__).resolve().parent
PLANE = Path("/tmp/mh04/arduplane")
DIGEST = "aac82da9b48daab10e72f46cd5d963f03ae8f488dd77a9fdc2efa41a18623785"


def world(folder):
    generate(folder)
    tree = ET.parse(folder / "mh03.sdf")
    w = tree.find("world")
    w.set("name", "mh04")
    w.find("physics/max_step_size").text = "0.002"
    m = w.find("model")
    m.find("pose").text = "0 0 0.08 0 0 0"
    for plugin in m.findall("plugin"):
        if plugin.get("name") == "mh::Power":
            add(plugin, "truth", str(folder / "truth.csv"))
        else:
            m.remove(plugin)
    for joint in m.findall("joint"):
        if joint.get("name") in ("m5", "m6"):
            joint.find("axis/limit/upper").text = "1.815142422"
        if joint.find("axis/limit/effort") is not None:
            joint.find("axis/limit/effort").text = "0.4"
    floor = add(w, "model", name="floor")
    add(floor, "static", "true")
    ground = add(floor, "link", name="ground")
    for link, size, z in [(ground, "100 100 0.1", -.05),
                           (m.find("link[@name='body']"), ".26 .30 .08", -.04)]:
        collision = add(link, "collision", name="contact")
        add(collision, "pose", f"0 0 {z} 0 0 0")
        add(add(add(collision, "geometry"), "box"), "size", size)
    ET.indent(tree)
    tree.write(folder / "mh04.sdf")
    (folder / "mh03.sdf").unlink()


def fly(link, processes, folder):
    events = dict(arm_ack=False, takeoff_ack=False, land_mode=False, land_complete=False)

    def now():
        return float((folder / "truth.csv").read_text().splitlines()[-1].split(",")[0])

    phase = "ready"
    start = time.monotonic()
    tick = 0
    armed = False
    mode = -1
    next_cmd = 0
    while time.monotonic() - start < 125:
        if any(p.poll() is not None for p in processes):
            raise RuntimeError("Simulator exited")
        msg = link.recv_match(blocking=True, timeout=.5)
        if not msg:
            continue
        kind = msg.get_type()
        if kind == "STATUSTEXT":
            print(tick, msg.text)
            if phase == "land" and "Land complete" in msg.text:
                events["land_complete"] = True
        if kind == "COMMAND_ACK":
            print(tick, "ACK", msg.command, msg.result)
            if msg.result == 0 and msg.command in (400, 22):
                events["arm_ack" if msg.command == 400 else "takeoff_ack"] = True
        if kind == "HEARTBEAT":
            mode = msg.custom_mode
            armed = bool(msg.base_mode & 128)
            tick += 1
            print(tick, phase, "mode", mode, "armed", armed)
            if phase == "hold" and (not armed or mode != 15):
                raise RuntimeError("Unexpected mode or disarm during hover")
            if phase == "land" and mode == 20 and armed:
                events["land_mode"] = True
            if tick > 95:
                break
            link.mav.heartbeat_send(6, 8, 0, 0, 0)
            link.mav.rc_channels_override_send(1, 1, 1500, 1500, 1000, 1500,
                                               1500, 1500, 1500, 1500)
            if phase == "ready" and tick >= 4:
                if mode != 15:
                    link.mav.set_mode_send(1, 1, 15)
                elif not armed and tick > 27 and tick >= next_cmd:
                    link.mav.command_long_send(1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0)
                    next_cmd = tick + 3
                elif armed:
                    events["armed"] = events["takeoff"] = now()
                    link.mav.command_long_send(1, 1, 22, 0, 0, 0, 0, 0, 0, 0, 5)
                    phase = "hold"
                    next_cmd = tick + 23
            elif phase == "hold" and tick >= next_cmd:
                events["land"] = now()
                link.mav.set_mode_send(1, 1, 20)
                phase = "land"
            elif phase == "land" and mode == 20 and not armed:
                events["disarm"] = now()
                (folder / "events.json").write_text(json.dumps(events, indent=2) + "\n")
                print("DISARMED")
                return
    raise RuntimeError("Mission timeout")


def trial(folder, *, setup=world, control=fly, check=verify, defaults=HERE / "mh04.parm", rate=500):
    if hashlib.sha256(PLANE.read_bytes()).hexdigest() != DIGEST:
        raise RuntimeError("Unexpected ArduPlane version")
    folder.mkdir(parents=True)
    setup(folder)
    procs = []
    link = mavutil.mavlink_connection("udpin:127.0.0.1:14604", source_system=255)
    try:
        for name, args in [
            ("gz", ["gz", "sim", "-s", "-r", "mh04.sdf"]),
            ("plane", [str(PLANE), "-w", "--model", "JSON:127.0.0.1",
                       "--sim-port-out", "19042", "--serial0", "udpclient:127.0.0.1:14604",
                       "--serial1", "none", "--serial2", "none", "--rate", str(rate),
                       "--speedup", "5", "--home", "-35.363262,149.165237,584,0",
                       "--defaults", str(defaults)])]:
            with (folder / (name + ".log")).open("w") as out:
                procs.append(sp.Popen(args, cwd=folder, stdout=out, stderr=sp.STDOUT,
                                      env={**os.environ, "GZ_PARTITION": "minihawk04"}))
            if name == "gz":
                time.sleep(1.5)
        control(link, procs, folder)
    finally:
        link.close()
        for p in procs:
            p.terminate()
        for p in procs:
            try:
                p.wait(timeout=3)
            except sp.TimeoutExpired:
                p.kill()
                p.wait()
    check(folder)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    trial(parser.parse_args().folder.resolve())
