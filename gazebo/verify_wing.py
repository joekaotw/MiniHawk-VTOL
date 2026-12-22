"""Use fixed windows tied to launch and motor shutdown, not best intervals."""
import json
from pathlib import Path

import numpy as np


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def evaluate(d, period):
    require(period in (.01, .02), "invalid sampling interval")
    require(all(np.isfinite(d[k]).all() for k in d.dtype.names), "nonfinite record")
    require(np.allclose(np.diff(d["t"]), period, atol=1e-7), "time gap")
    start = np.flatnonzero(d["launch"])
    require(len(start) and start[0] > 0 and np.all(d["launch"][start[0]:]), "no launch")
    t0 = d["t"][start[0]]
    coast = np.flatnonzero((d["t"] > t0 + 13) & (d["front"] < .01))
    require(len(coast) > 0, "no shutdown")
    cutoff = d["t"][coast[0]]
    departure = d[(d["t"] > t0) & (d["t"] < t0+7)]
    require(15 <= departure["speed"][0] <= 17, "launch speed")
    require(min(d["z"]) > -99, "ground impact")
    require(np.allclose(d["m1"]+d["m2"], d["front"], atol=1e-5), "thrust mismatch")
    result = dict(launch_s=t0, max_launch_loss_m=.08-min(departure["z"]),
                  motor_stop_s=cutoff)
    for label, t in (("powered", t0+7), ("glide", cutoff+3)):
        a = d[(d["t"] >= t-1e-6) & (d["t"] <= t+6+1e-6)]
        require(len(a) == round(6/period)+1, "short segment")
        def delta(name):
            return float(a[name][-1] - a[name][0])

        dx, loss = delta("x"), -delta("z")
        distance = float(np.hypot(dx, delta("y")))
        speed = a["speed"]
        require(abs(dx - np.trapezoid(a["vx"], a["t"])) < .1, "position mismatch")
        require(abs(loss + np.trapezoid(a["vz"], a["t"])) < .1, "height mismatch")
        require(min(a["vx"]) > 0 and not a["stall"].any(), "stall or reverse")
        for k in ("roll", "pitch"):
            require(max(abs(np.degrees(a[k]))) <= 25, "attitude")
        require(max(a["rear"]) <= .01, "rear thrust")
        result[label] = dict(start_s=t, dx_m=dx, horizontal_m=distance, loss_m=loss,
                             range_m=float(np.ptp(a["z"])), min_mps=min(speed), max_mps=max(speed),
                             max_alpha_deg=max(abs(np.degrees(a["alpha"]))),
                             mean_lift_N=np.mean(a["lift"]), mean_drag_N=np.mean(a["drag"]),
                             max_thrust_N=max(a["front"] + a["rear"]),
                             mean_W=np.mean(a["watts"]), electrical_Wh=np.trapezoid(a["watts"], a["t"])/3600)
        if label == "powered":
            require(min(a["m1"]) > .05 and min(a["m2"]) > .05 and dx >= 70, "insufficient forward thrust or travel")
            require(min(speed) >= 12 and max(speed) <= 22, "powered speed")
            require(np.ptp(a["z"]) <= 3, "height range")
        else:
            require(max(a["front"]+a["rear"]) <= .01, "residual thrust")
            require(min(speed) >= 10 and max(speed) <= 23, "glide speed")
            require(2 <= loss <= 25 and distance >= 4*loss, "glide ratio or sink")
            result[label]["glide_ratio"] = distance / loss
    return result


def check(folder):
    d = np.genfromtxt(folder / "wing.csv", names=True, delimiter=",")
    period = round(float(d["t"][1]-d["t"][0]), 4)
    result = evaluate(d, period)
    idx = np.searchsorted(d["t"], result["glide"]["start_s"]+2)
    for key, value, reason in [
        ("t", 0, "time gap"), ("stall", 1, "stall or reverse"),
        ("x", np.nan, "nonfinite record"), ("rear", .1, "rear thrust"),
        ("roll", 1, "attitude"), ("speed", 5, "glide speed"),
        ("front", .2, "thrust mismatch")]:
        bad = d.copy()
        bad[key][idx] = value
        try:
            evaluate(bad, period)
        except ValueError as exc:
            require(str(exc) == reason, str(exc))
        else:
            raise AssertionError(key)
    print("Rejected seven invalid traces")
    print(json.dumps(result, indent=2))
    (folder / "metrics.json").write_text(json.dumps(result, indent=2)+"\n")
    print("PASS MH05")


if __name__ == "__main__":
    import sys
    check(Path(sys.argv[1]))
