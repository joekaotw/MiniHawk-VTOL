"""MH09 simulation-only transition schedules and test matrix."""
import argparse
from dataclasses import asdict, dataclass
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

import power
import waypoints
from mission import trial
from verify_flight import require


@dataclass(frozen=True)
class Case:
    speed: int = 16
    height: int = 28
    soc: float = 1
    grams: int = 0
    rate: int = 500


CASES = dict(nominal=Case(), slow=Case(speed=14), fast=Case(speed=18),
             low=Case(height=20), high=Case(height=36), mid=Case(soc=.8),
             depleted=Case(soc=.6), light=Case(grams=40), heavy=Case(grams=80),
             combined=Case(18,20,.6,80), fine=Case(rate=1000))

# climb speed, tilt down, transition time, tilt up, braking deceleration
SCHEDULES = dict(old=(2.5,15,1000,75,1.3), alpha=(1.6,18,1500,55,1.25),
                 beta=(1.8,14,700,90,1.38))
KEYS = ("Q_WP_SPD_UP","Q_TILT_RATE_DN","Q_TRANSITION_MS","Q_TILT_RATE_UP","Q_TRANS_DECEL")


def prepare(folder, case, schedule):
    require(0 < case.soc <= 1 and 0 <= case.grams <= 80, "load or charge")
    waypoints.setup(folder, case.rate, "tuned")
    params = dict(zip(KEYS, SCHEDULES[schedule]))
    params["AIRSPEED_CRUISE"] = case.speed
    path = folder/"fbwa.parm"
    base = [s for s in path.read_text().splitlines() if s and s.split()[0] not in params]
    path.write_text("\n".join(base+[f"{k} {v}" for k,v in params.items()])+"\n")
    scene = folder/"mh04.sdf"
    tree = ET.parse(scene)
    model = tree.find("world/model[@name='minihawk']")
    model.find("plugin[@name='mh::Power']/soc").text = str(case.soc)
    if case.grams:
        body = model.find("link[@name='body']/inertial")
        boxes = power.BODY+[(case.grams/1000, (0,0,0), (.08,.05,.025))]
        mass, center, tensor = power.properties(boxes)
        body.find("mass").text = str(mass)
        body.find("pose").text = " ".join(map(str,center))+" 0 0 0"
        for i,j in zip(*np.triu_indices(3)):
            body.find("inertia/i"+"xyz"[i]+"xyz"[j]).text = str(tensor[i,j])
    tree.write(scene)
    total = sum(float(link.findtext("inertial/mass")) for link in model.findall("link"))
    require(abs(total-1.10-case.grams/1000)<1e-6, "mass")
    (folder/"case.json").write_text(json.dumps(dict(**asdict(case), mass=total,
        schedule=schedule),indent=2)+"\n")


def run(folder, case, schedule):
    trial(folder, rate=case.rate, defaults=folder/"fbwa.parm",
          setup=lambda p: prepare(p, case, schedule),
          control=lambda *args: waypoints.fly(*args, height=case.height, coast=True),
          check=lambda p: print("Trace ready", p))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("case", choices=CASES)
    parser.add_argument("schedule", choices=SCHEDULES)
    args = parser.parse_args()
    run(args.folder.resolve(), CASES[args.case], args.schedule)
