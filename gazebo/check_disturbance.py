"""Check injected disturbances separately from flight completion."""
from dataclasses import asdict
import json
from pathlib import Path
import sys

import numpy as np

from disturbance import TESTS
from measure_transition import load, evaluate
from verify_flight import require


def verify_inputs(d, f, info, settings):
    require(all(info[k]==v for k,v in asdict(settings).items()), "settings")
    require(abs(info["cg_shift_mm"]-.16*settings.battery_mm/1.10)<1e-6, "CG")
    require(min(np.linalg.eigvalsh(info["body_inertia"]))>0, "inertia")
    t = d["t"]
    east = settings.east + settings.gust*np.sin(2*np.pi*t/8)
    require(np.allclose(d["wind_e"],east,atol=2e-5) and
            np.allclose(d["wind_n"],settings.north), "wind")
    actual = np.sqrt((d["vx"]-settings.north)**2+(d["vy"]+east)**2+d["vz"]**2)
    require(np.allclose(d["airspeed"],actual,atol=.0002), "relative velocity")
    require(len(f)>5000 and all(np.isfinite(f[k]).all() for k in f.dtype.names)
            and np.allclose(np.diff(f["t"]),.01,atol=1e-7)
            and abs(f["t"][-1]-t[-1])<.05, "feedback clock")
    valid = f["t"]>1
    delay = f["t"]-f["source"]
    require(np.allclose(delay[valid],settings.delay,atol=1e-7), "delay")
    for field, sigma in [("gyro_x",.002),("accel_x",.03),("roll_error",np.deg2rad(.015))]:
        if settings.noisy:
            require(abs(np.mean(f[field]))<.06*sigma and
                    abs(np.std(f[field])-sigma)<.06*sigma, "noise")
        else:
            require(not f[field].any(), "noise")
    target = np.interp(f["source"][valid], f["t"], f["true_roll"])
    error = f["sent_roll"][valid]-target
    require(np.max(abs(error)) < (.003 if settings.noisy else 1e-5), "sent roll")
    return dict(gyro_sigma=float(np.std(f["gyro_x"])),accel_sigma=float(np.std(f["accel_x"])),
                roll_sigma_deg=float(np.degrees(np.std(f["roll_error"]))),
                delay_ms=float(1000*np.mean(delay[valid])),cg_shift_mm=info["cg_shift_mm"])


def report(folder):
    data = load(folder)
    d = data[0]
    feedback = np.genfromtxt(folder/"feedback.csv",names=True,delimiter=",")
    info = json.loads((folder/"effects.json").read_text())
    stats = verify_inputs(d,feedback,info,TESTS[folder.name])
    r = evaluate(data)
    air = d["airspeed"][(d["x"]>=230)&(d["x"]<=750)]
    r.update(stats, air_min=float(min(air)),air_max=float(max(air)),
             air_mae=float(np.mean(abs(air-16))))
    r["passed"] = bool(r["passed"] and min(air)>=12 and max(air)<=22)
    (folder/"metrics.json").write_text(json.dumps(r,indent=2)+"\n")
    print(folder.name,r["passed"],*[round(v,3) for v in (r["out"]["peak_m"],
          r["inbound"]["peak_m"],r["speed_mae"],r["height_mae"],r["air_min"],
          r["air_max"],r["miss_m"],r["pad_m"],r["overrun_m"])])
    return r


def faults(folder):
    d = load(folder)[0]
    feedback = np.genfromtxt(folder/"feedback.csv",names=True,delimiter=",")
    info = json.loads((folder/"effects.json").read_text())
    for reason in ("delay","noise","sent roll","CG","wind","relative velocity","feedback clock"):
        trace, f, meta = d.copy(),feedback.copy(),info.copy()
        if reason=="delay":
            f["source"][200] -= .005
        elif reason=="noise":
            f["gyro_x"] = 0
        elif reason=="sent roll":
            f["sent_roll"][500] += .2
        elif reason=="CG":
            meta["cg_shift_mm"] *= -1
        elif reason=="wind":
            trace["wind_e"] *= -1
        elif reason=="relative velocity":
            trace["airspeed"][100] += 1
        else:
            f["t"][2] = 0
        try:
            verify_inputs(trace,f,meta,TESTS["mix"])
        except ValueError as exc:
            require(str(exc)==reason,str(exc))
        else:
            raise AssertionError(reason)
        print("Rejected",reason)


def check(root):
    results = {name:report(root/name) for name in TESTS}
    faults(root/"mix")
    results["restore"] = json.loads((root/"restore.json").read_text())
    for phase in ("out","inbound"):
        require(abs(results["calm"][phase]["peak_m"]-results["restore"][phase]["peak_m"])<.25,
                "calm regression")
    require(all(r["passed"] for r in results.values()),"flight limits")
    print("PASS MH10")


if __name__=="__main__":
    check(Path(sys.argv[1]))
