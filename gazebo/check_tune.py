"""Validate a pair of tuned traces and the matching MH06 comparisons."""
import argparse
import json
from pathlib import Path

import numpy as np

from step_response import read, measure, evaluate
from verify_flight import require


def faults(folder):
    truth = np.genfromtxt(folder/"truth.csv", names=True, delimiter=",")
    events = np.array(json.loads((folder/"steps.json").read_text()))
    for key, value, reason in [("roll", np.nan, "invalid truth"),
                               ("frame", -1, "clock"), ("t", 0, "clock"),
                               ("m4", 1300, "landing")]:
        d = truth.copy()
        d[key][-1] = value
        try:
            evaluate(d, events, 500, False)
        except ValueError as error:
            require(str(error) == reason, reason)
        else:
            raise AssertionError(reason)
    for row, column, reason in [(20, 1, "mode"), (18, 3, "command"), (23, 0, "heartbeat")]:
        bad = events.copy()
        bad[row, column] = 0
        try:
            evaluate(truth, bad, 500, False)
        except ValueError as error:
            require(str(error) == reason, reason)
        else:
            raise AssertionError(reason)
    t = np.arange(140)/50
    ideal = np.minimum(t/.4, 1)
    r = measure(t, ideal)
    require(r["passed"] and abs(r["rise_s"]-.32) < .021, "known ramp")
    for bad in (-ideal, ideal*1.4, ideal*0, ideal+.3*np.sin(20*t)):
        require(not measure(t, bad)["passed"], "invalid response")
    print("PASS seven trace faults, known ramp and four bad responses")


def parameters(folder):
    return dict(line.split() for line in (folder/"fbwa.parm").read_text().splitlines()
                if line.strip() and not line.startswith("#"))


def compare(base, tuned, reverse_base, reverse_tuned):
    faults(base)
    results = []
    for rate, reverse, reference, candidate in [(500, False, base, tuned),
                                                 (1000, True, reverse_base, reverse_tuned)]:
        old, new = parameters(reference), parameters(candidate)
        changes = {k for k in old.keys() | new.keys() if old.get(k) != new.get(k)}
        require(changes == {f"Q_A_RAT_{a}_{k}" for a in ("RLL","PIT","YAW") for k in "PID"},
                "unmatched settings")
        before, after = read(reference, rate, reverse), read(candidate, rate, reverse)
        print(rate, before["score"], after["score"], after["passed"])
        require(after["passed"] and after["score"] < before["score"], "acceptance")
        results.append(new)
    for key in results[0]:
        if key.startswith("Q_A_RAT_"):
            require(results[0][key] == results[1][key], "changed gains")
    print("PASS MH07")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("base", type=Path)
    parser.add_argument("tuned", type=Path)
    parser.add_argument("reverse_base", type=Path)
    parser.add_argument("reverse_tuned", type=Path)
    args = parser.parse_args()
    compare(args.base, args.tuned, args.reverse_base, args.reverse_tuned)
