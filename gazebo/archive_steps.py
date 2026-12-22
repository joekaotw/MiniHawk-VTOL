"""Preserve every tenth power sample plus extrema and cutoff from all samples."""
import json
from pathlib import Path
import sys
import numpy as np
from envelope import KEYS
from export_fw import export
from verify_flight import require


def extract(source, folder):
    export(source, KEYS)
    for name in ("att.csv", "tecs.csv", "readback.json"):
        (folder/name).write_bytes((source/name).read_bytes())
    rows = np.loadtxt(source/"power.csv", delimiter=",", skiprows=1, usecols=(0,3,4,5,6))
    require(np.isfinite(rows).all() and len(rows)>1000 and np.all(np.diff(rows[:,0])>0),
            "power samples")
    np.savetxt(folder/"battery.csv", rows[::10], delimiter=",", fmt="%.8g",
               header="t,volts,amps,soc,cutoff", comments="")
    result = dict(samples=len(rows), min_volts=float(min(rows[:,1])),
                  max_amps=float(max(rows[:,2])), cutoff=bool(rows[:,4].any()))
    (folder/"battery.json").write_text(json.dumps(result,indent=2)+"\n")


if __name__ == "__main__":
    extract(Path(sys.argv[1]), Path(sys.argv[2]))
