"""Measure the pilot-command response from Gazebo NED truth."""
import json
from pathlib import Path

import numpy as np

from verify_flight import require


def measure(t, ratio):
    require(len(t) >= 100 and np.isfinite(ratio).all(), "step data")
    def crossing(level):
        hits = np.flatnonzero(ratio >= level)
        return float(t[hits[0]]) if len(hits) else None

    lo, hi = crossing(.1), crossing(.9)
    error = abs(1-ratio)
    outside = np.flatnonzero(error > .2)
    index = int(outside[-1])+1 if len(outside) else 0
    settled = float(t[index]) if index < len(t) else None
    peak = max(0., float(max(ratio)-1))
    steady = float(np.mean(error[t >= 2.3]))
    ok = hi is not None and settled is not None and settled <= 1.8 and peak <= .35 and steady <= .15
    return dict(rise_s=hi-lo if hi is not None else None, settle_s=settled,
                overshoot=peak, tail_mae=steady, mae=float(np.mean(error)), passed=ok)


def evaluate(d, e, rate, reverse):
    t = d["t"]
    require(len(t) > 1000 and all(np.isfinite(d[k]).all() for k in d.dtype.names), "invalid truth")
    require(np.allclose(np.diff(t), 10/rate, atol=1e-7) and
            np.all(np.diff(d["frame"]) == 10), "clock")
    require(e.ndim == 2 and e.shape[0] > 62 and e.shape[1] == 6 and
            np.isfinite(e).all(), "events")
    stamp = e[:, 0]
    require(t[0] < stamp[0] and stamp[-1] <= t[-1] and
            np.all(np.diff(stamp) > 0) and max(np.diff(stamp)) < 1.25 and
            min(np.diff(stamp[15:61])) > .75, "heartbeat")
    require(np.all(e[:15, 1] == 15) and np.all(e[15:61, 1] == 18) and
            np.all(e[61:, 1] == 20) and np.all(e[:-1, 2] == 1) and e[-1, 2] == 0, "mode")
    require(abs(d["h"][-1]) < .05 and max(d[k][-1] for k in ("m1","m2","m4")) <= 1050, "landing")
    values = (np.degrees(d["roll"]), np.degrees(d["pitch"]),
              np.gradient(np.degrees(np.unwrap(d["yaw"])), t))
    expected = np.zeros_like(e[:, 3:])
    rows = []
    for j in range(6):
        i = 18+5*j
        k = (5-j if reverse else j)//2
        sign = (-1)**(j+int(reverse))
        target = sign * (6, 4 if sign > 0 else 5, 18)[k]
        expected[i:i+3, k] = sign*(100, 100, 150)[k]
        delta = t-stamp[i]
        mask = (delta >= 0) & (delta < 2.8)
        require(stamp[i+3]-stamp[i] >= 2.8, "short command")
        rows.append(dict(axis=("roll","pitch","yaw_rate")[k], target=target, start=stamp[i],
                         **measure(delta[mask], values[k][mask]/target)))
    require(np.array_equal(expected, e[:, 3:]), "command")
    active = (t >= stamp[17]) & (t < stamp[60])
    quiet = (t >= stamp[60]-10) & (t < stamp[60])
    height = float(max(abs(d["h"][active]-10)))
    angle = float(max(max(abs(v[active])) for v in values[:2]))
    residual = [float(max(abs(v[quiet]))) for v in values]
    stable = height <= 2 and angle <= 20 and max(residual) <= 2
    return dict(steps=rows, height_error_m=height, angle_deg=angle, residual=residual,
                score=float(np.mean([r["mae"] for r in rows])),
                passed=bool(stable and all(r["passed"] for r in rows)))


def read(folder, rate, reverse):
    d = np.genfromtxt(folder/"truth.csv", names=True, delimiter=",")
    e = np.array(json.loads((folder/"steps.json").read_text()))
    return evaluate(d, e, rate, reverse)


def report(folder, rate, reverse):
    result = read(folder, rate, reverse)
    (folder/"response.json").write_text(json.dumps(result, indent=2)+"\n")
    print("Step gates", "PASS" if result["passed"] else "FAIL", result["score"])
    return result
