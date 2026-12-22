"""Evaluate Gazebo truth independently of the autopilot altitude estimate."""
import json
from pathlib import Path

import numpy as np


def require(valid, reason):
    if not valid:
        raise ValueError(reason)


def evaluate(data, events):
    require(len(data) > 501 and all(np.isfinite(data[k]).all() for k in data.dtype.names),
            "missing or nonfinite truth")
    t = data["t"]
    require(np.allclose(np.diff(t), .02, atol=1e-7)
            and np.all(np.diff(data["frame"]) == 10), "sample gap")
    armed, takeoff, land, disarm = [events[key] for key in ("armed", "takeoff", "land", "disarm")]
    require(t[0] <= armed <= takeoff < land - 10 < disarm <= t[-1], "event order")
    require(events["arm_ack"] and events["takeoff_ack"] and events["land_mode"]
            and events["land_complete"], "missing flight controller evidence")
    height = data["h"]
    radius = np.hypot(data["n"], data["e"])
    require(np.max(abs(height[t <= takeoff])) < .15, "not on ground")
    require(np.max(abs(data["roll"])) < .8 and np.max(abs(data["pitch"])) < .8,
            "excess tilt")
    end = np.searchsorted(t, land, side="right")
    hold = slice(end-501, end)
    require(t[end-501] > takeoff and t[end-1] - t[end-501] >= 10-1e-7, "short hold")
    require(np.max(abs(height[hold]-5)) <= .75, "hover altitude")
    require(np.max(radius[t >= takeoff]) <= 2, "position error")
    require(np.all(abs(data["vz"][hold]) < .5), "unstable hover")
    contact = np.flatnonzero((t > land) & (height <= .001))
    require(len(contact) > 0 and t[contact[0]] < disarm, "no touchdown before disarm")
    final = (t > land) & (height <= .15) & (t <= t[contact[0]])
    require(np.count_nonzero(final) >= 5, "insufficient final descent samples")
    require(np.max(abs(data["vz"][final])) <= .3, "fast touchdown")
    require(np.max(abs(height[contact[0]:])) <= .15 and abs(data["vz"][-1]) <= .3,
            "not settled")
    require(all(data[k][-1] <= 1000 for k in ("m1", "m2", "m4")), "motors running")
    return dict(hold_start_s=t[end-501], hold_end_s=t[end-1], samples=501,
                height_min_m=min(height[hold]), height_max_m=max(height[hold]),
                hover_radius_m=max(radius[hold]), mission_radius_m=max(radius),
                max_descent_speed_below_15cm_mps=max(abs(data["vz"][final])),
                contact_s=t[contact[0]], final_height_m=height[-1],
                final_vz_mps=data["vz"][-1], elapsed_s=disarm-takeoff)


def verify(folder):
    data = np.genfromtxt(folder / "truth.csv", delimiter=",", names=True)
    events = json.loads((folder / "events.json").read_text())
    result = evaluate(data, events)
    # Fault injection on recorded samples. Never edit the original trajectory.
    mid = np.searchsorted(data["t"], events["land"]-5)
    touch = np.searchsorted(data["t"], result["contact_s"])
    for field, i, value, error in [
        ("h", mid, 4.24, "hover altitude"), ("n", mid, 2.01, "position error"),
        ("vz", touch-1, -.31, "fast touchdown"), ("t", mid, 0, "sample gap"),
        ("h", mid, np.nan, "missing or nonfinite truth"),
        ("m4", -1, 1400, "motors running")]:
        bad = data.copy()
        bad[field][i] = value
        try:
            evaluate(bad, events)
        except ValueError as exc:
            require(str(exc) == error, str(exc))
        else:
            raise AssertionError(field)
    print("Rejected six invalid traces")
    print(json.dumps(result, indent=2))
    (folder / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
    print("PASS MH04")


if __name__ == "__main__":
    import sys
    verify(Path(sys.argv[1]))
