"""MH08 local Gazebo / ArduPlane mission, N and E in metres."""
import argparse
import json
from pathlib import Path
import time

from mission import trial
from tune import prepare

POINTS = [(230, 0), (360, 40), (500, 40), (630, 0), (770, 0)]
PAD = (920, 0)
ENERGY = dict(TRIM_THROTTLE=34, TECS_SYNAIRSPEED=1, TECS_TIME_CONST=3.5,
              TECS_THR_DAMP=.6, TECS_PTCH_DAMP=.45, TECS_INTEG_GAIN=.22,
              TECS_RLL2THR=6)
PROFILES = {
    "base": {},
    "energy": ENERGY,
    "time": dict(ENERGY, RLL2SRV_TCONST=.28, PTCH2SRV_TCONST=.28),
    "a": dict(ENERGY, RLL_RATE_P=.11, RLL_RATE_I=.18, RLL_RATE_D=.002,
              PTCH_RATE_P=.07, PTCH_RATE_I=.20, PTCH_RATE_D=.002,
              RLL2SRV_TCONST=.35, PTCH2SRV_TCONST=.35),
    "b": dict(ENERGY, RLL_RATE_P=.14, RLL_RATE_I=.22, RLL_RATE_D=.003,
              PTCH_RATE_P=.10, PTCH_RATE_I=.25, PTCH_RATE_D=.003,
              RLL2SRV_TCONST=.28, PTCH2SRV_TCONST=.28),
}
PROFILES["approach"] = dict(PROFILES["b"], Q_TRANS_DECEL=1.8)
PROFILES["tuned"] = dict(PROFILES["b"], Q_TRANS_DECEL=1.30)


def setup(folder, rate, profile):
    prepare(folder, rate, "c", True)
    params = dict(WP_RADIUS=20, ROLL_LIMIT_DEG=30)
    params.update(PROFILES[profile])
    path = folder/"fbwa.parm"
    lines = [line for line in path.read_text().splitlines() if not line or line.split()[0] not in params]
    path.write_text("\n".join(lines)+"\n")
    with path.open("a") as f:
        for key, value in params.items():
            f.write(f"{key} {value}\n")


def fly(link, processes, folder, height=28, coast=False):
    m = link.mav
    items = [(16, 0, 0, 0), (84, 0, 0, height)] + [(16, n, e, height) for n, e in POINTS]
    items.append((85, *PAD, 0))
    tick = 0
    uploaded = started = False
    events = []
    deadline = time.monotonic()+320
    while tick < 240 and time.monotonic() < deadline:
        if any(p.poll() is not None for p in processes):
            raise RuntimeError("simulation exited")
        msg = link.recv_match(blocking=True, timeout=8)
        if not msg:
            raise RuntimeError("no heartbeat")
        kind = msg.get_type()
        if kind in ("MISSION_REQUEST", "MISSION_REQUEST_INT"):
            i = msg.seq
            cmd, n, e, h = items[i]
            m.mission_item_int_send(1, 1, i, 6, cmd, 0, 1, 0, 0, 0, 0,
                                    round((-35.363262+n/111319.5)*1e7),
                                    round((149.165237+e/90780)*1e7), h)
        if kind == "MISSION_ACK":
            if msg.type != 0:
                raise RuntimeError(str(msg))
            uploaded = True
            events.append(["upload", tick, msg.type])
        if kind == "MISSION_ITEM_REACHED":
            events.append(["reached", tick, msg.seq])
            print(msg)
        if kind == "STATUSTEXT":
            events.append(["text", tick, msg.text])
            print(tick, msg.text)
        if kind != "HEARTBEAT":
            continue
        tick += 1
        m.heartbeat_send(6, 8, 0, 0, 0)
        m.rc_channels_override_send(1, 1, 1500, 1500, 1000, 1500, 1500, 1500, 1500, 1500)
        mode, armed = msg.custom_mode, bool(msg.base_mode & 128)
        row = (folder/"wing.csv").read_text().splitlines()[-1].split(",")
        events.append(["mode", tick, mode, armed, float(row[0])])
        if tick % 5 == 0:
            print(tick, mode, armed, *row[2:6])
        if tick == 8:
            m.mission_count_send(1, 1, len(items))
        if tick < 26 or not uploaded:
            continue
        if started and not armed:
            (folder/"events.json").write_text(json.dumps(events)+"\n")
            if coast:
                # Keep the physics running through rotor spin-down after disarm.
                if link.recv_match(type="HEARTBEAT", blocking=True, timeout=8) is None:
                    raise RuntimeError("missing post-disarm heartbeat")
            print("DISARMED")
            return
        if not armed:
            if mode != 15:
                m.set_mode_send(1, 1, 15)
            elif tick % 3 == 1:
                m.command_long_send(1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0)
        else:
            started = True
            if mode != 10:
                m.set_mode_send(1, 1, 10)
    raise RuntimeError("mission timeout")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("profile", choices=PROFILES)
    parser.add_argument("--rate", type=int, choices=(500, 1000), default=500)
    args = parser.parse_args()
    d = args.folder.resolve()
    trial(d, rate=args.rate, defaults=d/"fbwa.parm",
          setup=lambda path: setup(path, args.rate, args.profile),
          control=fly, check=lambda path: print("Trace ready", path))
