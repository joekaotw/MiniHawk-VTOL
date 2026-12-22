"""Run MH10 scenarios with the MH09 controller in one local simulator."""
import argparse
from dataclasses import dataclass, asdict, replace
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from envelope import CASES, prepare
from mission import trial
import power
from verify_flight import require
from waypoints import fly


@dataclass(frozen=True)
class Disturbance:
    north: float = 0
    east: float = 0
    gust: float = 0
    noisy: bool = False
    delay: float = 0
    battery_mm: int = 0
    seed: int = 1701


MIX = Disturbance(east=1, gust=.5, noisy=True, delay=.010, battery_mm=20)
TESTS = dict(calm=Disturbance(), head=Disturbance(north=-2), cross=Disturbance(east=2),
             gust=Disturbance(gust=1.5), noise=Disturbance(noisy=True),
             delay=Disturbance(delay=.010), forward=Disturbance(battery_mm=20),
             aft=Disturbance(battery_mm=-20), mix=MIX, repeat=replace(MIX, seed=1702))


def setup(folder, settings):
    require(abs(settings.battery_mm)<=20 and 0<=settings.delay<=.05, "scenario")
    prepare(folder, CASES["nominal"], "alpha")
    file = folder/"mh04.sdf"
    tree = ET.parse(file)
    model = tree.find("world/model[@name='minihawk']")
    plugin = model.find("plugin[@name='mh::Power']")
    wind = f"{settings.north} {settings.east} {settings.gust}"
    for name, value in dict(feedback_log=folder/"feedback.csv", lag=settings.delay,
                            noisy=str(settings.noisy).lower(), seed=settings.seed,
                            wind_ne_gust=wind).items():
        ET.SubElement(plugin, name).text = str(value)
    body = model.find("link[@name='body']/inertial")
    boxes = list(power.BODY)
    mass, (x,y,z), size = boxes[1]
    require(mass==.16, "battery")
    boxes[1] = (mass, (x+settings.battery_mm/1000,y,z), size)
    total, center, tensor = power.properties(boxes)
    initial = np.fromstring(body.findtext("pose"), sep=" ")[:3]
    require(abs(total-float(body.findtext("mass")))<1e-9, "body mass")
    body.find("pose").text = " ".join(map(str,center))+" 0 0 0"
    for i,j in zip(*np.triu_indices(3)):
        body.find("inertia/i"+"xyz"[i]+"xyz"[j]).text = str(tensor[i,j])
    tree.write(file)
    info = dict(**asdict(settings), cg_shift_mm=(center[0]-initial[0])*total*1000/1.10,
                body_inertia=tensor.tolist())
    (folder/"effects.json").write_text(json.dumps(info,indent=2)+"\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("scenario", choices=TESTS)
    args = parser.parse_args()
    d = args.folder.resolve()
    trial(d, defaults=d/"fbwa.parm", setup=lambda p: setup(p, TESTS[args.scenario]),
          control=lambda *args: fly(*args, coast=True),
          check=lambda p: print("Trace ready", p))
