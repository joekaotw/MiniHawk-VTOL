"""Compare transition windows in the MH09 or MH10 evidence directory."""
import json
import sys
from pathlib import Path


def plot(root, names):
    values = [(name,json.loads((root/name/"metrics.json").read_text())) for name in names]
    end = 114+36*len(values)
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 960 {end+36}" width="960" height="{end+36}">',
           '<rect width="100%" height="100%" fill="#ffffff"/>',
           '<g font-family="sans-serif" font-size="14" fill="#1c3548">',
           '<text x="32" y="36" font-size="22" font-weight="bold">MiniHawk   /   Peak height error during transition</text>',
           '<text x="32" y="62">Metres from target   ·   Shorter bars indicate smaller errors   ·   Limit 5 m</text>']
    for x,title in [(32,"Case"),(196,"To forward flight"),(500,"To vertical flight"),(804,"Min. voltage")]:
        svg.append(f'<text x="{x}" y="96" font-weight="bold">{title}</text>')
    for i,(name,r) in enumerate(values):
        y = 114+i*36
        if i%2 == 0:
            svg.append(f'<rect x="26" y="{y}" width="906" height="32" fill="#eff4f7"/>')
        svg.append(f'<text x="32" y="{y+21}">{name}</text>')
        for key,x,c in [("out",196,"#086d80"),("inbound",500,"#c66128")]:
            v = r[key]["peak_m"]
            width = min(220,v*44)
            svg.append(f'<rect x="{x}" y="{y+8}" width="{width:.2f}" height="16" fill="{c}"/>')
            svg.append(f'<text x="{x+width+8}" y="{y+21}">{v:.2f}</text>')
        svg.append(f'<text x="804" y="{y+21}">{r["min_volts"]:.3f} V</text>')
    svg.append('</g></svg>')
    (root/"transitions.svg").write_text("\n".join(svg)+"\n")


if __name__ == "__main__":
    plot(Path(sys.argv[1]), sys.argv[2:])
