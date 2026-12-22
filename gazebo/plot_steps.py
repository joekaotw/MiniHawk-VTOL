"""Draw paired pilot step responses, with sign and command size normalized."""
from pathlib import Path
import json

import numpy as np

ROOT = Path(__file__).resolve().parents[1]/"reports/mh07"


def curves(folder):
    data = np.genfromtxt(folder/"truth.csv", names=True, delimiter=",")
    t = data["t"]
    values = dict(roll=np.degrees(data["roll"]), pitch=np.degrees(data["pitch"]),
                  yaw_rate=np.gradient(np.degrees(np.unwrap(data["yaw"])), t))
    for row in json.loads((folder/"response.json").read_text())["steps"]:
        dt = t-row["start"]
        keep = (dt >= 0) & (dt <= 2.8)
        yield row["axis"], row["target"], dt[keep], values[row["axis"]][keep]/row["target"]


def draw(root):
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 960 565" width="960" height="565">',
           '<rect width="960" height="565" fill="white"/>',
           '<g font-family="sans-serif" font-size="14" fill="#183146">',
           '<text x="42" y="32" font-size="21" font-weight="bold">MH07   /   Step response</text>',
           '<text x="42" y="56">Response as % of signed command    ·    Solid positive    /    Dashed negative</text>',
           '<text x="688" y="35" fill="#b45027">MH06 baseline</text>',
           '<text x="830" y="35" fill="#006e75">MH07 C</text>']
    for col, pair in enumerate([("xbase","fc7"), ("reversebase","rc7")]):
        left = 114+col*428
        label = ["500 Hz    /    standard order", "1000 Hz    /    reverse order"][col]
        svg.append(f'<text x="{left}" y="91" font-weight="bold">{label}</text>')
        for row, name in enumerate(["Roll", "Pitch", "Yaw rate"]):
            bottom = 216+row*143
            if col == 0:
                svg.append(f'<text x="14" y="{bottom-30}">{name}</text>')
            svg.append(f'<rect x="{left}" y="{bottom-90}" width="378" height="30" fill="#e1f3ef"/>')
            for y in (0, 100):
                top = bottom-y*.75
                svg.append(f'<path d="M{left},{top}h378" stroke="#95aeb9"/>')
                svg.append(f'<text x="{left-7}" y="{top+4}" text-anchor="end">{y}</text>')
        for folder, color in zip(pair, ["#b45027", "#006e75"]):
            for axis, target, t, ratio in curves(root/folder):
                bottom = 216+143*["roll","pitch","yaw_rate"].index(axis)
                points = " ".join(f"{left+135*x:.1f},{bottom-75*y:.1f}" for x,y in zip(t,ratio))
                dash = 'stroke-dasharray="6 4"' if target < 0 else ""
                svg.append(f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="2" {dash}/>')
        for tick in (0, 1, 2, 2.8):
            svg.append(f'<text x="{left+135*tick}" y="528" text-anchor="middle">{tick}</text>')
    svg.append('<text x="320" y="553">Seconds from command    ·    Shading shows ±20%</text></g></svg>')
    (root/"steps.svg").write_text("\n".join(svg)+"\n")


if __name__ == "__main__":
    draw(ROOT)
