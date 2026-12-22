"""MH09 acceptance matrix. Keep the MH08 reference limits on standard flights."""
from copy import deepcopy
from dataclasses import asdict
from pathlib import Path
import sys

from envelope import CASES
from measure_transition import evaluate, load, report
from verify_flight import require
import verify_fw


def faults(data):
    for reason in ("time gap","mass","schedule","battery","mission order","disarm",
                   "vertical","return tilt","excess height","excess bank"):
        sample = deepcopy(data)
        d, events, case, params, pack = sample
        if reason == "time gap":
            d["t"][2] = 0
        elif reason == "mass":
            case["mass"] += .01
        elif reason == "schedule":
            params["Q_TRANSITION_MS"] = 1
        elif reason == "battery":
            pack["cutoff"] = True
        elif reason == "mission order":
            events.remove(next(e for e in events if e[0]=="reached" and e[2]==4))
        elif reason == "disarm":
            events[-1][3] = True
        elif reason == "vertical":
            d["rear"][d["x"]<0.2] = 0
        elif reason == "return tilt":
            d["right_deg"][(d["x"]>910)&(d["z"]>20)] = 70
        elif reason == "excess height":
            d["z"][(d["x"]>50)&(d["x"]<55)] += 10
        else:
            d["roll"][(d["x"]>850)&(d["x"]<870)] = .81
        try:
            result = evaluate(sample)
        except ValueError as error:
            require(str(error)==reason, str(error))
        else:
            require(reason.startswith("excess") and not result["passed"], reason)
        print("Rejected", reason)


def check(root):
    scores = {}
    for name in ("old","beta","alpha",*(k for k in CASES if k!="nominal")):
        folder = root/name
        settings = load(folder)[2]
        test = CASES.get(name,CASES["nominal"])
        require(all(settings[k]==v for k,v in asdict(test).items()), "wrong case")
        require(settings["schedule"]==(name if name in ("old","beta") else "alpha"), "profile")
        scores[name] = report(folder)
        if name not in ("old","beta"):
            require(scores[name]["passed"], name)
        if name in ("old","alpha","fine"):
            inputs = verify_fw.load(folder)
            # The one changed MH08 check is the intentional transition deceleration.
            profile = dict(verify_fw.PROFILES["tuned"])
            profile["Q_TRANS_DECEL"] = 1.3 if name=="old" else 1.25
            result = verify_fw.evaluate(inputs,profile,test.rate)
            require(result["limits"], "standard regression")
            print(name, "MH08 attitude MAE", result["roll_mae"], result["pitch_mae"])
    for phase in ("out","inbound"):
        for name in ("alpha","fine"):
            require(scores[name][phase]["peak_m"] < scores["old"][phase]["peak_m"],phase)
    faults(load(root/"alpha"))
    print("PASS MH09")


if __name__ == "__main__":
    check(Path(sys.argv[1]))
