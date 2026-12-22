"""Assess both tilt changes from Gazebo truth, independently of mode requests."""
import json
from pathlib import Path
import sys

import numpy as np

from envelope import CASES, KEYS, SCHEDULES
from verify_flight import require
from waypoints import POINTS, PAD


def load(folder):
    def read(name):
        return json.loads((folder/(name+".json")).read_text())
    return (np.genfromtxt(folder/"wing.csv", names=True, delimiter=","),
            read("events"), read("case"), read("readback"), read("battery"))


def evaluate(data):
    d, events, case, params, pack = data
    rate, height, speed = (case[k] for k in ("rate","height","speed"))
    require(rate in (500,1000) and len(d)>2000 and all(np.isfinite(d[k]).all()
            for k in d.dtype.names), "invalid trace")
    t, x, y, h = d["t"], d["x"], -d["y"], d["z"]-.08
    require(np.allclose(np.diff(t),10/rate,atol=1e-7), "time gap")
    require(not d["launch"].any() and abs(h[0])<.1, "launch")
    require(abs(case["mass"]-1.1-case["grams"]/1000)<1e-6, "mass")
    expected = dict(zip(KEYS,SCHEDULES[case["schedule"]]))
    expected["AIRSPEED_CRUISE"] = speed
    require(all(np.isclose(params[k],v) for k,v in expected.items()), "schedule")
    require(abs(d["soc"][0]-case["soc"])<.001 and max(np.diff(d["soc"]))<=0 and
            0<d["soc"][-1]<case["soc"] and not pack["cutoff"] and
            pack["min_volts"]>=12.8, "battery")
    require([e[2] for e in events if e[0]=="upload"]==[0] and
            [e[2] for e in events if e[0]=="reached" and e[2]>0]==list(range(1,7)),
            "mission order")
    messages = [e[2] for e in events if e[0]=="text"]
    require("Transition done" in messages and "Land complete" in messages, "incomplete")
    modes = [e for e in events if e[0]=="mode"]
    auto = next(i for i,e in enumerate(modes) if e[2]==10 and e[3])
    require(all(e[2]==10 and e[3] for e in modes[auto:-1]) and
            modes[-1][2:4]==[10,False] and t[-1]-modes[-1][4]>.5, "disarm")
    require(abs(h[-1])<.05 and d["speed"][-1]<.1 and
            d["front"][-1]+d["rear"][-1]<.01, "settled")
    distance = np.hypot(x-PAD[0],y)
    misses = [np.hypot(x-n,y-e) for n,e in POINTS]
    peak_miss = float(max(min(r) for r in misses))
    require(min(np.diff([r.argmin() for r in misses]))>0, "waypoints")
    axes = np.vstack([d["left_deg"],d["right_deg"]])
    horizontal = np.sqrt(np.maximum(0,d["speed"]**2-d["vz"]**2))
    def first(mask):
        hits = np.flatnonzero(mask)
        require(len(hits)>0, "missing transition")
        return int(hits[0])

    start = first((h>height*.7)&(np.min(axes,axis=0)<80))
    cruise = first(x>=200)
    back = first(x>=770)
    hover = first((distance<=10)&(horizontal<=1)&(h>height*.6)&(t>t[back]))
    require(start<cruise<back<hover, "phase order")
    for mask in [(h>3)&(h<height*.65)&(t<t[start]),
                 (h>2)&(h<height*.6)&(t>t[hover])]:
        require(mask.sum()>rate/10 and max(abs(axes[:,mask]-90).flat)<20
                and min(d["rear"][mask])>.1, "vertical")
    fixed = (x>=230)&(x<=750)
    require(fixed.sum()>rate and min(d["vx"][fixed])>0 and
            max(abs(axes[:,fixed]).flat)<5 and max(d["rear"][fixed])<=.01, "cruise")
    def segment(a,b):
        sl = slice(a,b+1)
        for angle in axes[:,sl]:
            require(np.any((angle>=30)&(angle<=60)), "tilt motion")
        return dict(seconds=float(t[b]-t[a]), peak_m=float(max(abs(h[sl]-height))),
                    min_m=float(min(h[sl])), max_m=float(max(h[sl])),
                    attitude_deg=float(np.degrees(max(max(abs(d[k][sl])) for k in ("roll","pitch")))),
                    peak_speed=float(max(d["speed"][sl])),
                    high_alpha_s=float(np.sum((d["stall"][sl]>0)&(d["speed"][sl]>=5))*10/rate))

    out, inbound = segment(start,cruise), segment(back,hover)
    require(max(abs(axes[:,hover]-90))<15 and d["rear"][hover]>.1, "return tilt")
    result = dict(out=out, inbound=inbound, miss_m=peak_miss, pad_m=float(distance[-1]),
                  entry_speed=float(d["speed"][back]), soc_inbound=float(d["soc"][back]),
                  overrun_m=float(max(0.,max(x)-920)), min_volts=pack["min_volts"],
                  soc_end=float(d["soc"][-1]), cruise_mean=float(np.mean(d["speed"][fixed])),
                  speed_mae=float(np.mean(abs(d["speed"][fixed]-speed))),
                  height_mae=float(np.mean(abs(h[fixed]-height))),
                  duration_s=modes[-1][4]-modes[auto][4])
    result["passed"] = bool(all(s["peak_m"]<=5 and s["attitude_deg"]<=45 for s in (out,inbound))
        and out["seconds"]<=25 and inbound["seconds"]<=30 and peak_miss<=20
        and distance[-1]<=2 and result["speed_mae"]<=1.5 and result["height_mae"]<=1.5)
    return result


def report(path):
    r = evaluate(load(path))
    (path/"metrics.json").write_text(json.dumps(r,indent=2)+"\n")
    print(path.name, r["passed"], *[round(v,3) for v in (
        r["out"]["peak_m"],r["inbound"]["peak_m"],r["out"]["attitude_deg"],
        r["inbound"]["attitude_deg"],r["overrun_m"],r["miss_m"],r["pad_m"],
        r["speed_mae"],r["height_mae"],r["min_volts"],r["soc_end"])])
    return r


if __name__ == "__main__":
    for arg in sys.argv[1:]:
        report(Path(arg))
