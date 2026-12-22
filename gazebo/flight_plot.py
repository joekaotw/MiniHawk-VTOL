"""Plot the archived MH04 truth samples. Run in the farm dev image."""
import json
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def render(folder):
    fig, axes = plt.subplots(3, 1, figsize=(11, 7), sharex=True)
    fig.subplots_adjust(left=.11, bottom=.11, top=.83, right=.96, hspace=.26)
    fig.text(.11, .92, "MiniHawk VTOL    /    Vertical flight", size=21, weight="bold")
    fig.text(.11, .87, "MH04     •     ArduPlane 4.7.3 + Gazebo     •     50 Hz simulator truth",
             color="#465870", size=11)
    for i, color in enumerate(("#2865be", "#00967c", "#c55a1b"), 1):
        root = folder / f"run{i}"
        trace = np.genfromtxt(root / "truth.csv", names=True, delimiter=",")
        events = json.loads((root / "events.json").read_text())
        x = trace["t"] - events["takeoff"]
        valid = x >= -1
        for ax, y in zip(axes, (trace["h"], np.hypot(trace["n"], trace["e"]), trace["vz"])):
            ax.plot(x[valid], y[valid], color=color, lw=1.6, alpha=.85,
                    linestyle=("-", "--", ":")[i-1], label=f"Run {i}")
    for ax, name in zip(axes, ["Height (m)", "Offset (m)", "Climb rate (m/s)"]):
        ax.set_ylabel(name)
        ax.grid(axis="y", color="#e0e8f0")
        ax.spines[["top", "right", "left"]].set_visible(False)
        ax.axvspan(13, 23, color="#c4eee4", alpha=.5, lw=0)
        ax.axvline(23, color="#28685c", lw=1)
    axes[0].set_ylim(-.3, 6.4)
    axes[0].text(18, 5.7, "10 s hover", ha="center", color="#20574c")
    axes[0].text(23.6, 5.7, "QLAND", color="#20574c")
    axes[0].legend(loc="upper right", frameon=False, ncol=3)
    axes[2].set_xlabel("Seconds from takeoff command   /   shaded interval rounded to 1 s")
    fig.savefig(folder / "flight.png", dpi=140)
    plt.close(fig)


if __name__ == "__main__":
    render(Path("reports/mh04"))
