"""Plot recorded MH05 state and the two predeclared measurement windows."""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def render(folder):
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(10, 7))
    fig.subplots_adjust(top=.8, bottom=.10, hspace=.28, left=.12, right=.96)
    fig.text(.12, .92, "MiniHawk   /   Powered flight and glide", weight="bold", size=19)
    fig.text(.12, .86, "Gazebo + ArduPlane FBWA    •    6 s samples shaded    •    No wind",
             color="#486581", size=11)
    for case, style in (("500", "-"), ("1000", "--")):
        run = folder / case
        d = np.genfromtxt(run / "wing.csv", names=True, delimiter=",")
        metrics = json.loads((run / "metrics.json").read_text())
        launch = metrics["launch_s"]
        t = d["t"] - launch
        valid = t >= 0
        for axis, y in zip(axes, [d["z"]-.08, d["speed"], d["front"]+d["rear"]]):
            axis.plot(t[valid], y[valid], style, lw=1.8, label=case+" Hz",
                      color="#194e85" if case == "500" else "#bd5508")
    for axis, label in zip(axes, ["Height change (m)", "Airspeed (m/s)", "Thrust (N)"]):
        axis.set_ylabel(label)
        axis.spines[["right", "top"]].set_visible(False)
        axis.grid(axis="y", alpha=.22)
        for phase, color in (("powered", "#dbeafe"), ("glide", "#cef4e5")):
            start = metrics[phase]["start_s"] - launch
            axis.axvspan(start, start+6, color=color, zorder=-2)
    axes[0].text(10, -16, "Powered", ha="center")
    axes[0].text(21, -6, "Glide", ha="center")
    axes[0].legend(frameon=False, loc="lower left")
    axes[-1].set_xlabel("Time after platform release (s)")
    fig.savefig(folder / "flight.png", dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    render(Path("reports/mh05"))
