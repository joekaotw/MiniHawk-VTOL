"""MH07 closed-loop step trials. SITL only."""
import argparse
import json
from pathlib import Path
import time

import transition
from mission import trial
from step_response import report

PROFILES = {
    "base": {},
    "a": {"RLL": (.42, .24, .005), "PIT": (.19, .16, .0016), "YAW": (.85, .22, .006)},
    "b": {"RLL": (.48, .28, .006), "PIT": (.27, .22, .002), "YAW": (1.25, .35, .008)},
    "c": {"RLL": (.48, .28, .006), "PIT": (.27, .22, .002), "YAW": (1.2, .35, .03)},
}


def prepare(folder, rate, profile, mission):
    transition.setup(folder, rate)
    path = folder / "fbwa.parm"
    params = dict(line.split() for line in path.read_text().splitlines()
                  if line.strip() and not line.startswith("#"))
    for axis, gains in PROFILES[profile].items():
        for term, gain in zip("PID", gains):
            params[f"Q_A_RAT_{axis}_{term}"] = gain
    if not mission:
        for ch in (1, 2, 4):
            for key, value in dict(MIN=1000, MAX=2000, TRIM=1500, DZ=0).items():
                params[f"RC{ch}_{key}"] = value
        params.update(Q_A_ANGLE_MAX=30, Q_PLT_Y_RATE=60, Q_PLT_Y_EXPO=0, Q_PLT_Y_RATE_TC=.10)
    path.write_text("# Simulation only\n"+"".join(f"{k} {v}\n" for k, v in params.items()))


def steps(link, procs, folder, reverse):
    m = link.mav
    tick = 0
    start = None
    events = []
    complete = False
    deadline = time.monotonic()+240
    while time.monotonic() < deadline:
        if any(p.poll() is not None for p in procs):
            raise RuntimeError("simulator exited")
        msg = link.recv_match(blocking=True, timeout=.5)
        if not msg:
            continue
        if msg.get_type() == "STATUSTEXT":
            print(tick, msg.text)
            if "Land complete" in msg.text:
                complete = True
        if msg.get_type() != "HEARTBEAT":
            continue
        tick += 1
        mode, armed = msg.custom_mode, bool(msg.base_mode & 128)
        t = float((folder/"truth.csv").read_text().splitlines()[-1].split(",")[0])
        m.heartbeat_send(6, 8, 0, 0, 0)
        if start is None:
            if tick >= 4 and mode != 15:
                m.set_mode_send(1, 1, 15)
            elif mode == 15 and not armed and tick >= 28 and tick % 3 == 1:
                m.command_long_send(1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0)
            elif mode == 15 and armed:
                start = tick
                m.command_long_send(1, 1, 22, 0, 0, 0, 0, 0, 0, 0, 10)
        elif not armed:
            if not complete or mode != 20 or tick-start <= 60:
                raise RuntimeError("early disarm")
            events.append([t, mode, False, 0, 0, 0])
            (folder/"steps.json").write_text(json.dumps(events)+"\n")
            print("DISARMED", t)
            return
        n = tick-start if start else -1
        rc = [0, 0, 0]
        if n == 14:
            m.set_mode_send(1, 1, 18)
        if 18 <= n < 48 and (n-18)%5 < 3:
            j = (n-18)//5
            axis = 2-j//2 if reverse else j//2
            rc[axis] = (150 if axis == 2 else 100)*(-1 if (j%2)^reverse else 1)
        if n == 60:
            m.set_mode_send(1, 1, 20)
        if n >= 0:
            events.append([t, mode, armed, *rc])
            print(n, t, mode, *rc)
        m.rc_channels_override_send(1, 1, 1500+rc[0], 1500+rc[1],
                                    1500 if 14 <= n < 60 else 1000,
                                    1500+rc[2], 1500, 1500, 1500, 1500)
    raise RuntimeError("timeout")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("folder", type=Path)
    p.add_argument("profile", choices=PROFILES)
    p.add_argument("--rate", type=int, choices=(500, 1000), default=500)
    p.add_argument("--reverse", action="store_true")
    p.add_argument("--mission", action="store_true")
    a = p.parse_args()
    d = a.folder.resolve()
    trial(d, rate=a.rate, defaults=d/"fbwa.parm",
          setup=lambda path: prepare(path, a.rate, a.profile, a.mission),
          control=transition.fly if a.mission else lambda *args: steps(*args, a.reverse),
          check=transition.check if a.mission else lambda path: report(path, a.rate, a.reverse))
