"""Exercise seven channels on the live Gazebo fixture."""
import json
import math
import os
import queue
import threading
from pathlib import Path
import subprocess as sp
import time
import xml.etree.ElementTree as ET

from bench import WORLD, build, command, publish

PARENTS = {1: "TiltMountRight", 2: "TiltMountLeft", 4: "body",
           5: "body", 6: "body", 7: "body", 8: "body"}
CHILDREN = {1: "RotorRight", 2: "RotorLeft", 4: "RotorRear",
            5: "TiltMountLeft", 6: "TiltMountRight", 7: "ElevonLeft", 8: "ElevonRight"}


frames = queue.Queue(maxsize=1)


def read_frames(stream):
    for line in stream:
        if not frames.full():
            frames.put_nowait(line)


def sample():
    time.sleep(0.1)
    frames.get(timeout=8)
    msg = json.loads(frames.get(timeout=8))
    result = {}
    for joint in msg["joint"]:
        ch = int(joint["name"][1:])
        assert joint["parent"] == PARENTS[ch] and joint["child"] == CHILDREN[ch]
        axis = joint["axis1"]
        expected = {1: {"x": 1}, 2: {"x": 1}, 4: {"z": 1},
                    5: {"y": -1}, 6: {"y": -1}, 7: {"y": 1}, 8: {"y": 1}}
        assert axis["xyz"] == expected[ch]
        result[ch] = axis.get("position" if ch >= 5 else "velocity", 0)
    assert result.keys() == PARENTS.keys()
    return result


def settle(target):
    end = time.monotonic() + 5
    consecutive = 0
    while True:
        actual = sample()
        if all(abs(actual[k] - v) <= (0.02 if k >= 5 else 0.5) for k, v in target.items()):
            consecutive += 1
        else:
            consecutive = 0
        if consecutive == 3:
            print(" ".join(f"M{k}={actual[k]:.6f}" for k in target))
            return
        if time.monotonic() > end:
            raise AssertionError((target, actual))


def exercise():
    targets = dict.fromkeys(PARENTS, 0.0)
    settle(targets)
    for ch, value in [(1, 40), (2, -60), (4, 100), (5, 90), (6, 45),
                      (7, 15), (8, -15), (7, -15), (8, 15), (6, 90)]:
        print("Command", ch, value)
        command(ch, value)
        targets[ch] = math.radians(value) if ch >= 5 else value
        settle(targets)
    for ch, value in [(3, 0), (5, -1), (6, 91), (7, 16), (8, -16),
                      (2, 1), (1, 101), (4, math.nan), (5, math.inf)]:
        try:
            command(ch, value)
        except ValueError:
            continue
        raise AssertionError((ch, value))
    print("Rejected 9 invalid commands")
    settle(targets)
    # Bypass the client to exercise the physics engine's own stops.
    for ch in (5, 7):
        command(ch, 0)
        targets[ch] = 0
        settle(targets)
    for ch, value in [(5, 2), (7, -0.5)]:
        publish(ch, value)
    targets[5] = math.pi / 2
    targets[7] = -math.pi / 12
    time.sleep(1)
    print("Raw overtravel")
    settle(targets)
    print("Return to zero")
    for ch in targets:
        command(ch, 0)
        targets[ch] = 0
        settle(targets)


def main():
    if not __debug__:
        raise RuntimeError("Run without Python optimization")
    os.environ["GZ_PARTITION"] = f"bench_{os.getpid()}"
    build()
    sp.run(["gz", "sdf", "-k", WORLD], check=True)
    model = ET.parse(WORLD).find("world/model")
    assert model.findtext("joint[@name='fixture']/parent") == "world"
    for link in model.findall("link"):
        if link.get("name").startswith(("Tilt", "Elevon")):
            origin = list(map(float, link.findtext("pose").split()))
            offset = list(map(float, link.findtext("visual/pose").split()))
            assert all(abs(origin[i] + offset[i]) < 1e-9 for i in range(3))
            assert offset[3:] == [180, 0, 0]
    log = Path("/tmp/mh02-server.log")
    with log.open("w") as stream:
        server = sp.Popen(["gz", "sim", "-s", "-r", WORLD], stdout=stream, stderr=stream)
        listener = sp.Popen(["gz", "topic", "-e", "-t", "/mh02/state", "--json-output"],
                            stdout=sp.PIPE)
        threading.Thread(target=read_frames, args=(listener.stdout,), daemon=True).start()
        try:
            exercise()
        finally:
            listener.terminate()
            listener.wait(timeout=5)
            server.terminate()
            try:
                server.wait(6)
            except sp.TimeoutExpired:
                server.kill()
                server.wait()
            print(log.read_text())
    assert "[Err]" not in log.read_text()
    print("PASS MH02")


if __name__ == "__main__":
    main()
