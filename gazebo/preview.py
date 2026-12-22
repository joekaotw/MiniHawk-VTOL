"""Orthographic review sheet from the verified mesh coordinates."""
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from check import ET, MODEL, inspect


def render(meshes):
    image = Image.new("RGB", (3200, 2000), "#101d2c")
    draw = ImageDraw.Draw(image)

    def label(x, y, text, size=22, color="#e3edf5"):
        font = ImageFont.truetype("DejaVuSans.ttf", 2 * size)
        draw.text((2*x, 2*y), text, font=font, fill=color)

    def view(cx, cy, scale, eye, right):
        eye = np.array(eye) / np.linalg.norm(eye)
        right = np.array(right) / np.linalg.norm(right)
        matrix = np.stack([right, np.cross(right, eye), eye], axis=1)
        faces, colors = [], []
        for name, xyz in meshes.items():
            rgb = (182, 208, 230)
            if name.startswith("Elevon"):
                rgb = (26, 206, 190)
            if name.startswith("Tilt"):
                rgb = (255, 146, 54)
            faces.append(xyz @ matrix)
            colors.extend([rgb] * len(xyz))
        faces = np.concatenate(faces)
        a, b, c = faces.transpose(1, 0, 2)
        n = np.cross(b-a, c-a)
        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-10)
        light = 0.44 + 0.63 * np.abs(n @ [-0.38, -0.52, 0.76])
        shades = np.clip(np.array(colors)*light[:, None], 0, 255).astype(int)
        pts = ((faces[:, :, :2]*scale + [cx, cy])*2).astype(int)
        for i in faces[:, :, 2].mean(axis=1).argsort():
            draw.polygon(pts[i].flatten().tolist(), fill=tuple(shades[i]))

    label(64, 42, "MiniHawk VTOL", 46)
    label(66, 111, "MH01   /   MH5     •     Static geometry     /     LOD 2", 22, "#99b4cf")
    label(1120, 61, "Elevons", 22, "#1ecebe")
    label(1290, 61, "Tilt mounts", 22, "#ff9236")
    draw.line((128, 320, 3072, 320), fill="#436078", width=2)
    view(513, 530, 1.09, [1, -0.55, 0.84], [0.55, 1, 0])
    view(1250, 394, 0.69, [0, 0, 1], [0, -1, 0])
    view(1290, 767, 1.19, [0, -1, 0], [1, 0, 0])
    label(976, 203, "TOP    /    Nose up", 19, "#99b4cf")
    label(976, 651, "SIDE    /    Nose right", 19, "#99b4cf")
    draw.line((1948, 1160, 3052, 1160), fill="#99b4cf", width=2)
    for x in (1948, 3052):
        draw.line((x, 1148, x, 1172), fill="#99b4cf", width=3)
    label(1206, 587, "800 mm", 20)
    label(64, 920, "Mesh projection    /    395.75 mm long    ×    800.00 mm wide    ×    102.52 mm high", 22)
    image.resize((1600, 1000), Image.Resampling.LANCZOS).save("reports/mh01.png")


if __name__ == "__main__":
    render(inspect(ET.parse(MODEL)))
