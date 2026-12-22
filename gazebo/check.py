"""MH01 geometry and live Gazebo scene checks. Run from the repository root."""
import os
from pathlib import Path
import subprocess as sp
import time
import xml.etree.ElementTree as ET

import numpy as np

MODEL = Path("gazebo/minihawk/model.sdf")
WORLD = "gazebo/mh01.sdf"
# Independent reference bounds in mm, in forward-left-up coordinates.
BOUNDS = {
    "Airframe": ([-231, -400, -43], [165, 400, 60]),
    "ElevonLeft": ([-159, 100, -8], [-110, 340, 4]),
    "ElevonRight": ([-159, -340, -8], [-110, -100, 4]),
    "TiltMountLeft": ([66, 107, -23], [94, 136, 9]),
    "TiltMountRight": ([66, -136, -23], [94, -107, 9]),
}


def read_mesh(path):
    data = path.read_bytes()
    count = int.from_bytes(data[80:84], "little")
    assert count and len(data) == 84 + 50 * count, path
    dtype = [("normal", "<3f"), ("xyz", "<(3,3)f"), ("attr", "<u2")]
    points = np.frombuffer(data, dtype=dtype, offset=84)["xyz"].astype(float)
    assert np.isfinite(points).all()
    return points


def inspect(root):
    assert root.findtext("model/static") == "true"
    assert len(root.findall("model/link")) == 1
    meshes = {}
    for visual in root.findall("model/link/visual"):
        name = visual.get("name")
        assert name in BOUNDS and name not in meshes, "parts"
        pose = visual.find("pose")
        assert pose.get("degrees") == "true"
        assert list(map(float, pose.text.split())) == [0, 0, 0, 180, 0, 0], "axes"
        mesh = visual.find("geometry/mesh")
        path = Path(mesh.findtext("uri").removeprefix("model://"))
        scale = list(map(float, mesh.findtext("scale").split()))
        assert scale == [0.001] * 3, "scale"
        xyz = read_mesh(path) * scale * [1, -1, -1] * 1000
        bounds = np.array([xyz.min((0, 1)), xyz.max((0, 1))])
        assert np.allclose(bounds, BOUNDS[name], atol=1, rtol=0), "position"
        meshes[name] = xyz
    assert meshes.keys() == BOUNDS.keys(), "parts"
    for part in ("Elevon", "TiltMount"):
        left = meshes[part + "Left"]
        right = meshes[part + "Right"] * [1, -1, 1]
        for func in (np.min, np.max):
            assert np.allclose(func(left, (0, 1)), func(right, (0, 1)), atol=1, rtol=0)
    body = meshes["Airframe"].reshape(-1, 3)
    assert abs(np.ptp(body[:, 1]) - 800) <= 1
    assert body[body[:, 2] > 50, 0].max() < -180  # fins above the tail
    return meshes


def negative_tests():
    for error in ("parts", "scale", "position", "axes"):
        root = ET.parse(MODEL)
        link = root.find("model/link")
        if error == "parts":
            link.remove(link.find("visual"))
        elif error == "scale":
            link.find(".//scale").text = "1 1 1"
        elif error == "axes":
            link.find(".//pose").text = "0 0 0 0 0 0"
        else:
            a, b = link.findall(".//uri")[1:3]
            a.text, b.text = b.text, a.text
        try:
            inspect(root)
        except AssertionError as exc:
            assert str(exc) == error, exc
            print("Rejected", error)
        else:
            raise AssertionError(error)


def live():
    os.environ["GZ_PARTITION"] = f"mh01_{os.getpid()}"
    for file in (MODEL, WORLD):
        sp.run(["gz", "sdf", "-k", file], check=True)
    server = sp.Popen(["gz", "sim", "-s", "-r", WORLD])
    try:
        for _ in range(8):
            assert server.poll() is None
            scene = sp.run(["gz", "service", "-s", "/world/mh01/scene/info",
                            "--reqtype", "gz.msgs.Empty", "--reptype", "gz.msgs.Scene",
                            "--timeout", "1500", "--req", ""],
                           capture_output=True, text=True, timeout=6).stdout
            if 'name: "minihawk"' in scene:
                break
            time.sleep(0.2)
        assert scene.count("visual {") == 5, scene
        for name in BOUNDS:
            filename = f"{Path.cwd()}/sim-ReducedGeometry/MH5_SimReduced_{name}_LOD-2.stl"
            assert f'filename: "{filename}"' in scene, name
        print("Gazebo scene: minihawk with five resolved visual meshes")
    finally:
        server.terminate()
        try:
            server.wait(timeout=6)
        except sp.TimeoutExpired:
            server.kill()
            server.wait()


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Run without Python optimization")
    for name, xyz in inspect(ET.parse(MODEL)).items():
        print(name, len(xyz), "triangles, mm", xyz.min((0, 1)).round(3),
              xyz.max((0, 1)).round(3))
    negative_tests()
    live()
    print("PASS MH01")
