"""MH06: one continuous MiniHawk SITL flight. No initial launch impulse."""
import argparse
import json
from pathlib import Path
import time

from forward import setup as wing_world
from mission import trial
from verify_transition import check


def setup(folder, rate):
    wing_world(folder, rate, platform=False)
    with (folder / "fbwa.parm").open("a") as stream:
        stream.write("""Q_TILT_RATE_UP 75
Q_TILT_RATE_DN 15
Q_TRANSITION_MS 1000
Q_TRANS_DECEL 2.5
AIRSPEED_MIN 12
AIRSPEED_CRUISE 16
""")


def fly(link, processes, folder):
    events = {}
    mode_log = []
    tick = 0
    airborne = None
    start = time.monotonic()

    def stamp():
        return float((folder / "truth.csv").read_text().splitlines()[-1].split(",")[0])

    def change(key, target):
        events[key] = stamp()
        link.mav.set_mode_send(1, 1, target)

    while time.monotonic()-start < 210:
        if any(p.poll() is not None for p in processes):
            raise RuntimeError("Simulator exited")
        msg = link.recv_match(blocking=True, timeout=.5)
        if not msg:
            continue
        kind = msg.get_type()
        if kind == "STATUSTEXT":
            print(tick, msg.text)
            if "Land complete" in msg.text:
                events["land_complete"] = stamp()
        if kind == "COMMAND_ACK":
            print(tick, "ACK", msg.command, msg.result)
            if msg.result == 0 and msg.command in (400, 22):
                events["arm_ack" if msg.command == 400 else "takeoff_ack"] = stamp()
        if kind != "HEARTBEAT":
            continue
        tick += 1
        mode, armed = msg.custom_mode, bool(msg.base_mode & 128)
        link.mav.heartbeat_send(6, 8, 0, 0, 0)
        mode_log.append([stamp(), mode, armed])
        if tick > 155:
            break
        if airborne is None:
            if mode != 15 and tick >= 4:
                link.mav.set_mode_send(1, 1, 15)
            elif mode == 15 and not armed and tick >= 28 and tick % 3 == 1:
                link.mav.command_long_send(1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0)
            elif mode == 15 and armed:
                airborne = tick
                events["takeoff"] = stamp()
                link.mav.command_long_send(1, 1, 22, 0, 0, 0, 0, 0, 0, 0, 18)
        elif not armed:
            if mode != 20 or "land" not in events:
                raise RuntimeError("Unexpected disarm")
            events["disarm"] = mode_log[-1][0]
            events["heartbeats"] = mode_log
            (folder / "events.json").write_text(json.dumps(events, indent=1)+"\n")
            print("DISARMED", events["disarm"])
            return
        elapsed = tick-airborne if airborne else -1
        pitch, throttle = 1500, 1000
        if 18 <= elapsed < 43:
            pitch, throttle = 1630, (1480 if elapsed < 26 else 1340)
        elif 43 <= elapsed < 72:
            throttle = 1500
        link.mav.rc_channels_override_send(1, 1, 1500, pitch, throttle, 1500,
                                           1500, 1500, 1500, 1500)
        if elapsed == 18:
            change("forward", 5)
        if elapsed == 43:
            change("return", 19)
        if elapsed == 72:
            change("land", 20)
        print(tick, mode, armed, elapsed, pitch, throttle, stamp())
    raise RuntimeError("Transition timeout")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("--rate", type=int, choices=(500, 1000), default=500)
    args = parser.parse_args()
    folder = args.folder.resolve()
    trial(folder, setup=lambda path: setup(path, args.rate), control=fly, check=check, rate=args.rate,
          defaults=folder / "fbwa.parm")
