"""Negative tests against a verified 500 Hz flight."""
from copy import deepcopy
from pathlib import Path
import sys

from verify_fw import evaluate, load, require


def check(folder, profile):
    original = load(folder)
    require(evaluate(original, profile, 500)["limits"], "positive control")
    for reason in ("invalid data", "simulation clock", "launch impulse", "wrong gains",
                   "mission order", "AUTO/disarm", "landing", "attitude alignment",
                   "controller clock", "TECS demand", "route", "fixed wing",
                   "speed", "altitude", "residual"):
        data = deepcopy(original)
        d, att, tecs, events, params = data
        cruise = (d["x"]>350) & (d["x"]<410)
        if reason == "invalid data":
            d["speed"][5] = float("nan")
        elif reason == "simulation clock":
            d["t"][8] = 0
        elif reason == "launch impulse":
            d["launch"][9] = 1
        elif reason == "wrong gains":
            params["PTCH_RATE_D"] = 0
        elif reason == "mission order":
            events.remove(next(e for e in events if e[0]=="reached" and e[2]==3))
        elif reason == "AUTO/disarm":
            events[-1][3] = True
        elif reason == "landing":
            d["y"][-1] = 3
        elif reason == "attitude alignment":
            att["p"] += 2
        elif reason == "controller clock":
            att["t"][1::2] -= .5
        elif reason == "TECS demand":
            tecs["hdem"] += 5
        elif reason == "route":
            d["y"][cruise] = 100
            d["y"][(d["x"]>330) & (d["x"]<=350)] = 100
        elif reason == "fixed wing":
            d["rear"][cruise] = 1
        elif reason == "speed":
            d["speed"][cruise] = 22.1
        elif reason == "altitude":
            d["z"][cruise] = 33
        elif reason == "residual":
            d["front"][-1] = .2
        try:
            result = evaluate(data, profile, 500)
        except ValueError as error:
            require(str(error) == reason, str(error))
        else:
            require(reason in ("speed","altitude","residual") and not result["limits"], reason)
        print("Rejected", reason)


if __name__ == "__main__":
    check(Path(sys.argv[1]), sys.argv[2])
