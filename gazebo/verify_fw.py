"""Check the complete local AUTO mission and compare control profiles."""
import json
from pathlib import Path
import sys

import numpy as np

from tune import PROFILES as VTOL
from verify_flight import require
from waypoints import POINTS, PAD, PROFILES


def load(path):
    def csv(name):
        return np.genfromtxt(path/(name+".csv"), names=True, delimiter=",")
    return (csv("wing"), csv("att"), csv("tecs"),
            json.loads((path/"events.json").read_text()),
            json.loads((path/"readback.json").read_text()))


def evaluate(data, profile, rate):
    d, att, tecs, events, params = data
    for table in (d, att, tecs):
        require(len(table) > 50 and all(np.isfinite(table[k]).all() for k in table.dtype.names),
                "invalid data")
    t = d["t"]
    require(np.allclose(np.diff(t), 10/rate, atol=1e-7), "simulation clock")
    require(not d["launch"].any(), "launch impulse")
    expected = dict(AIRSPEED_CRUISE=16, WP_RADIUS=20, ROLL_LIMIT_DEG=30,
                    ARSPD_TYPE=0, AHRS_EKF_TYPE=10, Q_TRANS_DECEL=2.5,
                    RLL_RATE_P=.08, RLL_RATE_I=.15, RLL_RATE_D=0,
                    PTCH_RATE_P=.04, PTCH_RATE_I=.15, PTCH_RATE_D=0,
                    TRIM_THROTTLE=45, TECS_SYNAIRSPEED=0)
    for axis, gains in VTOL["c"].items():
        for term, gain in zip("PID", gains):
            expected[f"Q_A_RAT_{axis}_{term}"] = gain
    expected.update(PROFILES[profile] if isinstance(profile, str) else profile)
    require(all(np.isclose(params[k], v) for k,v in expected.items()), "wrong gains")
    require([e[2] for e in events if e[0]=="upload"] == [0], "upload")
    require([e[2] for e in events if e[0]=="reached" and e[2]>0] == list(range(1,7)),
            "mission order")
    text = [e[2] for e in events if e[0]=="text"]
    require("Transition done" in text and "Land complete" in text, "mission incomplete")
    hb = [e for e in events if e[0]=="mode"]
    auto = next(i for i,e in enumerate(hb) if e[2]==10 and e[3])
    require(all(e[2]==10 and e[3] for e in hb[auto:-1]) and hb[-1][2:4]==[10,False],
            "AUTO/disarm")
    require(t[0] < hb[auto][4] < hb[-1][4] <= t[-1] and
            np.max(np.diff([e[4] for e in hb])) < 2, "heartbeat gap")
    h = d["z"]-.08
    x, east = d["x"], -d["y"]
    require(abs(h[0]) < .1 and abs(h[-1]) < .05 and d["speed"][-1]<.1, "ground")
    residual = float(d["rear"][-1]+d["front"][-1])
    climb = (h > 5) & (h < 22) & (x < 2)
    descent = (h > 2) & (h < 16) & (x > 900)
    for window in (climb, descent):
        require(window.sum() > rate/10 and min(d["rear"][window]) > .1 and
                all(max(abs(d[k][window]-90)) < 20 for k in ("left_deg","right_deg")),
                "VTOL phase")
    require(max(h[x < 10]) >= 26, "takeoff")
    distances = [np.hypot(x-n,east-e) for n,e in POINTS]
    misses = [float(min(v)) for v in distances]
    require(max(misses) <= 20 and min(np.diff([v.argmin() for v in distances]))>0, "route")
    offset = float(np.hypot(x[-1]-PAD[0], east[-1]-PAD[1]))
    require(offset <= 2, "landing")
    keep = (x >= 230) & (x <= 750)
    w = d[keep]
    require(len(w)>100 and np.ptp(w["x"])>518 and min(w["vx"])>0, "short cruise")
    require(max(w["rear"])<.01 and max(abs(w["left_deg"]))<5 and
            max(abs(w["right_deg"]))<5 and not w["stall"].any(), "fixed wing")
    start, end = w["t"][0], w["t"][-1]

    def section(table):
        m = table[(table["t"] >= start) & (table["t"] <= end)]
        require(len(m)>50 and m["t"][0]-start<.2 and end-m["t"][-1]<.2 and
                np.all((np.diff(m["t"])>0) & (np.diff(m["t"])<.2)), "controller clock")
        return m

    a, energy = section(att), section(tecs)
    require(max(abs(energy["hdem"]-28)) < .5 and max(abs(energy["spdem"]-16)) < 1,
            "TECS demand")
    def mae(x):
        return float(np.mean(abs(x)))
    for key, field in [("r","roll"), ("p","pitch")]:
        ref = np.interp(a["t"],t,np.degrees(d[field]))
        require(mae(a[key]-ref)<.5, "attitude alignment")
    v = w["speed"]
    err = h[keep]-28
    result = dict(final_thrust_N=residual, overrun_m=float(max(x)-PAD[0]), speed_mae=mae(v-16), height_mae=mae(err),
                  roll_mae=mae(a["rdes"]-a["r"]), pitch_mae=mae(a["pdes"]-a["p"]),
                  speed_min=float(min(v)), speed_max=float(max(v)), height_peak=float(max(abs(err))),
                  miss_m=misses, pad_error_m=offset, cruise_s=float(end-start),
                  approach_max_m=float(max(h[x>=770])), duration_s=hb[-1][4]-hb[auto][4])
    result["limits"] = bool(residual < .01 and min(v)>=12 and max(v)<=22 and result["speed_mae"]<=1.5 and
                            result["height_mae"]<=1.5 and result["height_peak"]<=4 and
                            result["roll_mae"]<=6 and result["pitch_mae"]<=3)
    return result


def main(root):
    scores = {}
    for name in ("base","energy","time","a","b","final500","final1000",
                 "early","early1000","tuned500","tuned1000"):
        folder = root/name
        key = name.removesuffix("1000").removesuffix("500")
        profile = {"final":"b", "early":"approach"}.get(key, key)
        result = evaluate(load(folder), profile, 1000 if name.endswith("1000") else 500)
        scores[name] = result
        print(name, result["limits"], *[round(result[k],4) for k in
              ("speed_mae","height_mae","roll_mae","pitch_mae")])
        (folder/"metrics.json").write_text(json.dumps(result, indent=2)+"\n")
    for name in ("tuned500","tuned1000"):
        score = scores[name]
        require(score["limits"], "limits")
        for k in ("speed_mae","height_mae"):
            require(score[k]<scores["base"][k], "TECS comparison")
        for k in ("roll_mae","pitch_mae"):
            require(score[k]<min(scores["energy"][k],scores["time"][k]), "attitude comparison")
        require(score["overrun_m"]<scores[name.replace("tuned","final")]["overrun_m"], "approach")
    print("PASS MH08")


if __name__ == "__main__":
    main(Path(sys.argv[1]))
