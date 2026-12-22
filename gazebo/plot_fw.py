"""Draw the MH08 comparison using the archived Gazebo truth samples."""
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]/"reports/mh08"


def draw(root):
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 960 710" width="960" height="710">',
           '<rect width="960" height="710" fill="white"/>',
           '<g font-family="sans-serif" font-size="14" fill="#183146">',
           '<text x="52" y="34" font-size="22" font-weight="bold">MiniHawk  /  Five-waypoint AUTO flight</text>',
           '<text x="52" y="61">Gazebo truth    ·    500 Hz    ·    Calm air</text>',
           '<text x="585" y="56" fill="#aa4822">Baseline</text>',
           '<text x="695" y="56" fill="#006975">Selected</text>',
           '<text x="796" y="56" fill="#716398">Target</text>']
    traces = [np.genfromtxt(root/n/"wing.csv", delimiter=",", names=True)
              for n in ("base", "tuned500")]
    for row, (title, low, high, ticks, target) in enumerate([
            ("Route  /  East (m)", -20, 60, [0, 20, 40], None),
            ("Cruise speed (m/s)", 12, 30, [12, 16, 20, 24, 28], 16),
            ("Cruise height (m)", 25, 31, [26, 28, 30], 28),
            ("Approach  /  North of landing pad (m)", -40, 20, [-40, -20, 0, 20], 0)]):
        top = 104+154*row
        left, right = [(0, 960), (230, 750), (230, 750), (0, 20)][row]
        def px(v):
            return 92+808*(v-left)/(right-left)
        def py(v):
            return top+100*(high-v)/(high-low)
        svg.append(f'<text x="52" y="{top-14}" font-weight="bold">{title}</text>')
        for tick in ticks:
            y = py(tick)
            svg.append(f'<path d="M92 {y}h808" stroke="#d4dfe3"/>')
            svg.append(f'<text x="80" y="{y+5}" text-anchor="end">{tick}</text>')
        if target is not None:
            svg.append(f'<path d="M92 {py(target)}h808" stroke="#716398" stroke-dasharray="5 3"/>')
        for x in [[0,230,360,500,630,770,920],[230,360,500,630,750],
                  [230,360,500,630,750],[0,5,10,15,20]][row]:
            svg.append(f'<text x="{px(x)}" y="{top+118}" text-anchor="middle">{x}</text>')
        for d, color in zip(traces, ["#aa4822","#006975"]):
            x = d["x"]
            y = [-d["y"], d["speed"], d["z"]-.08, x-920][row]
            if row == 3:
                x = d["t"]-d["t"][np.argmax(x >= 880)]
            keep = np.flatnonzero((x>=left)&(x<=right))[::3]
            points = " ".join(f"{px(x[i]):.1f},{py(y[i]):.1f}" for i in keep)
            svg.append(f'<polyline points="{points}" stroke="{color}" stroke-width="2" fill="none"/>')
        if row==0:
            for x,y in [(230,0),(360,40),(500,40),(630,0),(770,0)]:
                svg.append(f'<circle cx="{px(x)}" cy="{py(y)}" r="5" stroke="#716398" fill="white"/>')
    svg.append('<text x="110" y="700">Top three panels use north distance (m). Bottom panel uses seconds after crossing 880 m north.</text></g></svg>')
    (root/"mission.svg").write_text("\n".join(svg)+"\n")


if __name__ == "__main__":
    draw(ROOT)
