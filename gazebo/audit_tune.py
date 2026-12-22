"""Read back the simulation gains from ArduPlane's onboard log."""
import json
import math
from pathlib import Path
import sys

from pymavlink import mavutil
from verify_flight import require


def audit(folder):
    expected = {k: float(v) for line in (folder/"fbwa.parm").read_text().splitlines()
                if not line.startswith("#") and line.strip()
                for k, v in [line.split()]
                if k.startswith(("Q_A_RAT_", "Q_PLT_", "Q_A_ANGLE_MAX"))}
    require(len(expected) in (9, 13), "parameter count")
    log = mavutil.mavlink_connection(str(folder/"logs/00000001.BIN"))
    actual = {}
    while (msg := log.recv_match(type="PARM")) is not None:
        if msg.Name in expected:
            require(math.isclose(msg.Value, expected[msg.Name], abs_tol=1e-6), msg.Name)
            actual[msg.Name] = msg.Value
    require(actual.keys() == expected.keys(), "missing parameters")
    (folder/"readback.json").write_text(json.dumps(actual, indent=2)+"\n")
    print(folder.name, "verified", len(actual))


if __name__ == "__main__":
    for path in sys.argv[1:]:
        audit(Path(path))
