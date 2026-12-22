"""Check one continuous Gazebo trace against the MH06 contract."""
import json
from pathlib import Path

import numpy as np

from verify_flight import require


def evaluate(d, events):
    t = d["t"]
    require(len(t) > 1000 and all(np.isfinite(d[k]).all() for k in d.dtype.names),
            "incomplete trace")
    dt = round(float(t[1]-t[0]), 4)
    require(dt in (.01, .02) and np.allclose(np.diff(t), dt, atol=1e-7), "time gap")
    require(not d["launch"].any(), "platform launch")
    arm, start, ack, fw, back, land, complete, end = [
        events[k] for k in ("arm_ack", "takeoff", "takeoff_ack", "forward",
                            "return", "land", "land_complete", "disarm")]
    require(t[0] < arm <= start <= ack < fw < back < land < complete <= end <= t[-1],
            "event order")
    hb = events["heartbeats"]
    require(hb[-1][1:] == [20, False] and hb[-1][0] == end, "missing auto disarm")
    for a, b, mode in [(start, fw, 15), (fw, back, 5), (back, land, 19), (land, end, 20)]:
        active = [row for row in hb if a < row[0] < b]
        require(active and all(m == mode and armed for _, m, armed in active), "mode")
    require(max(np.diff([row[0] for row in hb])) < 2, "heartbeat gap")

    def section(a, b):
        return d[(t >= a-1e-6) & (t <= b+1e-6)]

    def radius(data):
        return np.hypot(data["x"]-data["x"][0], data["y"]-data["y"][0])

    def vertical(data):
        angles = np.r_[data["left_deg"], data["right_deg"]]
        require(max(abs(angles-90)) <= 15, "vertical axes")
        require(all(min(data[k]) > .1 for k in ("m1", "m2", "rear")), "hover thrust")

    require(np.all(np.diff([row[0] for row in hb]) > 0), "heartbeat order")
    require(max(abs(d["z"][t <= start]-.08)) < .15, "airborne start")
    climb = section(start, fw)
    initial = section(fw-2, fw)
    require(max(climb["speed"]) <= 6, "launch assist")
    require(max(abs(initial["z"]-.08-18)) <= 1 and max(radius(climb)) <= 2, "takeoff")
    vertical(initial)
    transition = section(fw, land)
    require(min(transition["z"])-.08 >= 5, "altitude floor")
    max_att = max(max(abs(transition[key])) for key in ("roll", "pitch"))
    require(np.degrees(max_att) <= 45, "attitude")
    require(np.max(abs(np.diff(transition["speed"]))) < 1, "speed discontinuity")

    # Stop before the mode request, independently of message transport latency.
    cruise = section(back-7, back-1)
    require(len(cruise) == round(6/dt)+1 and cruise["t"][0] > fw, "short cruise")
    dx = np.ptp(cruise["x"])
    require(min(cruise["vx"]) > 0 and dx >= 70, "forward travel")
    require(abs(np.trapezoid(cruise["vx"], cruise["t"]) - dx) < .1, "velocity integral")
    require(min(cruise["speed"]) >= 12 and max(cruise["speed"]) <= 22, "airspeed")
    require(np.ptp(cruise["z"]) <= 3 and not cruise["stall"].any(), "cruise stability")
    require(max(cruise["rear"]) <= .01 and min(cruise["m1"]) > .05
            and min(cruise["m2"]) > .05, "cruise thrust")
    require(max(abs(np.r_[cruise["left_deg"], cruise["right_deg"]])) <= 5, "forward axes")
    hover = section(land-10, land)
    require(len(hover) == round(10/dt)+1 and hover["t"][0] > back, "short hover")
    vertical(hover)
    require(max(hover["speed"]) <= 1 and max(radius(hover)) <= 2
            and np.ptp(hover["z"]) <= 1.5, "hover stability")
    for a, b in ((fw, cruise["t"][0]), (back, hover["t"][0])):
        for k in ("right_deg", "left_deg"):
            angles = section(a, b)[k]
            require(np.any((angles >= 30) & (angles <= 60)), "missing tilt motion")

    descent = section(land, end)
    contact = np.flatnonzero(descent["z"] <= .081)
    require(max(radius(descent)) <= 2, "landing drift")
    require(len(contact) and descent["t"][contact[0]] < complete, "no contact")
    approach = descent[:contact[0]+1]
    final = approach[approach["z"] <= .23]
    require(len(final) >= 5 and max(abs(final["vz"])) <= .30, "touchdown speed")
    require(max(abs(descent["z"][contact[0]:]-.08)) <= .15 and
            descent["front"][-1]+descent["rear"][-1] <= .01, "not settled")
    outbound = section(fw, cruise["t"][0])
    inbound = section(back, hover["t"][0])
    flight = section(start, end)
    high_alpha = (inbound["stall"] > 0) & (inbound["speed"] >= 5)
    return dict(high_alpha_inbound_s=float(np.sum(high_alpha)*dt), duration_s=end-start, takeoff_m=initial["z"][-1]-.08,
                minimum_outbound_m=min(outbound["z"])-.08,
                minimum_inbound_m=min(inbound["z"])-.08,
                peak_attitude_deg=np.degrees(max_att), cruise_distance_m=dx,
                cruise_speed_mps=[min(cruise["speed"]), max(cruise["speed"])],
                cruise_height_range_m=np.ptp(cruise["z"]),
                cruise_rear_max_N=max(cruise["rear"]),
                braking_distance_m=max(radius(inbound)), hover_height_m=np.mean(hover["z"])-.08,
                hover_range_m=np.ptp(hover["z"]), hover_drift_m=max(radius(hover)),
                hover_speed_max_mps=max(hover["speed"]), touchdown_speed_mps=max(abs(final["vz"])),
                landing_offset_m=np.hypot(descent["x"][-1], descent["y"][-1]),
                landing_drift_m=max(radius(descent)), end_soc=flight["soc"][-1],
                energy_Wh=np.trapezoid(flight["watts"], flight["t"])/3600)


def check(folder):
    data = np.genfromtxt(folder / "wing.csv", names=True, delimiter=",")
    events = json.loads((folder / "events.json").read_text())
    result = evaluate(data, events)
    def reject(bad, records, expected):
        try:
            evaluate(bad, records)
        except ValueError as exc:
            require(str(exc) == expected, str(exc))
        else:
            raise AssertionError(expected)

    for key, when, value, reason in [
        ("launch", events["takeoff"], 1, "platform launch"),
        ("x", events["forward"], np.nan, "incomplete trace"),
        ("t", events["return"], 0, "time gap"),
        ("z", events["forward"]+1, 4, "altitude floor"),
        ("rear", events["return"]-4, .1, "cruise thrust"),
        ("left_deg", events["return"]-4, 40, "forward axes"),
        ("right_deg", events["land"]-4, 20, "vertical axes"),
        ("x", events["land"]-4, -100, "hover stability"),
        ("vz", result["duration_s"]+events["takeoff"]-1, -.4, "touchdown speed")]:
        bad = data.copy()
        if reason == "touchdown speed":
            idx = np.flatnonzero((data["t"] > events["land"]) & (data["z"] <= .2))[0]
        else:
            idx = np.searchsorted(data["t"], when)
        bad[key][idx] = value
        reject(bad, events, reason)
    heartbeats = [list(row) for row in events["heartbeats"]]
    heartbeats[-1][2] = True
    reject(data, dict(events, heartbeats=heartbeats), "missing auto disarm")
    print("Rejected ten invalid records")
    print(json.dumps(result, indent=2))
    (folder / "metrics.json").write_text(json.dumps(result, indent=2)+"\n")
    print("PASS MH06")


if __name__ == "__main__":
    import sys
    check(Path(sys.argv[1]))
