"""Plot the two MH06 flights against time since the takeoff command."""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

root = Path(__file__).resolve().parents[1] / "reports" / "mh06"
fig, axes = plt.subplots(3, 1, figsize=(10, 6), sharex=True, layout="constrained")
for rate, color, style in [(500, "#006579", "-"), (1000, "#db6210", "--")]:
    folder = root / str(rate)
    d = np.genfromtxt(folder / "wing.csv", delimiter=",", names=True)
    e = json.loads((folder / "events.json").read_text())
    t = d["t"] - e["takeoff"]
    for ax, y in zip(axes, [d["z"]-.08, d["speed"], d["right_deg"]]):
        ax.plot(t, y, style, color=color, label=f"{rate} Hz", linewidth=1.7)
    if rate == 500:
        boundaries = [e[k]-e["takeoff"] for k in ("takeoff", "forward", "return", "land", "disarm")]
        for i, label in enumerate(["Vertical climb", "Forward flight", "Brake and hover", "Vertical landing"]):
            a, b = boundaries[i:i+2]
            axes[0].text((a+b)/2, 1.05, label, transform=axes[0].get_xaxis_transform(), ha="center")
            for ax in axes:
                ax.axvspan(a, b, color=["#ecf4f8", "#fcf3e8"][i%2], zorder=-1)
for ax, label in zip(axes, ["Height (m)", "Speed (m/s)", "Right rotor axis (deg)"]):
    ax.set_ylabel(label)
    ax.grid(axis="y", alpha=.35)
    ax.spines[["top", "right"]].set_visible(False)
axes[0].legend(loc="lower center", ncol=2)
axes[-1].set(xlim=(0, boundaries[-1]+1), xlabel="Time since takeoff command (s)", yticks=[0, 30, 60, 90])
fig.suptitle("MiniHawk   /   MH06     Continuous flight in calm air", weight="bold", fontsize=15)
fig.savefig(root / "flight.png", dpi=130)
