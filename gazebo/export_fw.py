"""Export controller targets and actual parameters from the local DataFlash log."""
import csv
import json
from pathlib import Path
import sys

from pymavlink import mavutil

from verify_flight import require
from waypoints import PROFILES

KEYS = set().union(*PROFILES.values()) | {
    "Q_TRANS_DECEL", "AIRSPEED_MIN", "AIRSPEED_CRUISE", "ROLL_LIMIT_DEG", "WP_RADIUS", "ARSPD_TYPE",
    "RLL_RATE_FF", "PTCH_RATE_FF", "TECS_SPDWEIGHT", "AHRS_EKF_TYPE",
    *(f"Q_A_RAT_{axis}_{term}" for axis in ("RLL", "PIT", "YAW") for term in "PID"),
}


def export(folder, extra=()):
    keys = KEYS.union(extra)
    params = {}
    log = mavutil.mavlink_connection(str(folder/"logs/00000001.BIN"))
    with (folder/"att.csv").open("w") as a, (folder/"tecs.csv").open("w") as b:
        att, tecs = csv.writer(a, lineterminator="\n"), csv.writer(b, lineterminator="\n")
        att.writerow(["t", "rdes", "r", "pdes", "p"])
        tecs.writerow(["t", "height", "hdem", "speed", "spdem", "throttle", "pitch"])
        while (s := log.recv_match(type=["PARM", "ATT", "TECS"])) is not None:
            if s.get_type() == "PARM":
                if s.Name in keys:
                    params[s.Name] = s.Value
            elif s.get_type() == "ATT":
                att.writerow([s.TimeUS/1e6, s.DesRoll, s.Roll, s.DesPitch, s.Pitch])
            else:
                tecs.writerow([s.TimeUS/1e6, s.h, s.hdem, s.sp, s.spdem, s.th, s.ph])
    require(params.keys() == keys, f"Missing {keys-params.keys()}")
    (folder/"readback.json").write_text(json.dumps(params, indent=2, sort_keys=True)+"\n")


if __name__ == "__main__":
    for arg in sys.argv[1:]:
        export(Path(arg))
