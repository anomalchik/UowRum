"""Exercise CSV import, camera poses and PLY via independent forward projection."""
import csv
import json
import math
import random
import subprocess
import sys
import tempfile
from pathlib import Path

from PIL import Image

exe = Path(sys.argv[1]).resolve()
with tempfile.TemporaryDirectory() as temp:
    root = Path(temp)
    views = []
    for i in range(3):
        name = f"{i}.png"
        Image.new("RGB", (720, 480), (31 + i, 83, 100)).save(root / name)
        views.append(dict(photo=name, width=720, height=480,
                          metadata=dict(orientation=1, equivalent_35mm=36)))
    (root / "project.json").write_text(json.dumps(dict(schema=2, mode="object", views=views)))
    rng = random.Random(103)
    points = [(rng.uniform(-0.8, 0.8), rng.uniform(-0.6, 0.6), rng.uniform(4, 7))
              for _ in range(80)]
    with (root / "pairs.csv").open("w") as pairs, (root / "observations.csv").open("w") as obs:
        pairs.write("frame1,frame2,features1,features2,mutual,f_inliers,h_inliers,status\n")
        obs.write("frame1,frame2,id1,id2,x1,y1,x2,y2,f_inlier,h_inlier\n")
        for a, b in [(0, 1), (0, 2), (1, 2)]:
            pairs.write(f"{a+1},{b+1},80,80,80,80,0,EPIPOLAR_SUPPORT\n")
            for j, (x, y, z) in enumerate(points):
                u, v = 359.5 + 720*x/z, 239.5 + 720*y/z
                obs.write(f"{a+1},{b+1},{j},{j},{u-a*360/z},{v},{u-b*360/z},{v},1,0\n")

    output = root / "result"
    command = [exe, "align", root, root, output]
    subprocess.run(command, check=True)
    assert subprocess.run(command, capture_output=True).returncode != 0
    report = json.loads((output / "cameras.json").read_bytes())
    assert all(c["registered"] for c in report["cameras"])
    lines = (output / "sparse.ply").read_text().splitlines()
    cloud = [list(map(float, line.split())) for line in lines[lines.index("end_header")+1:]]
    assert len(cloud) == report["points"] == len(points)
    assert all(p[3:] == [32, 83, 100] for p in cloud)
    with (output / "tracks.csv").open() as file:
        tracks = list(csv.DictReader(file))
    assert len(tracks) == 3 * len(points)
    for row in tracks:
        p = cloud[int(row["point"])]
        cam = report["cameras"][int(row["frame"])-1]
        x, y, z = (sum(cam["R"][3*i+j] * p[j] for j in range(3)) + cam["t"][i] for i in range(3))
        assert z > 0
        assert math.hypot(cam["fx"]*x/z+cam["cx"]-float(row["x"]),
                          cam["fy"]*y/z+cam["cy"]-float(row["y"])) < 0.01
    command[-1] = root / "broken"
    assert report["focal_scale"] == 1 and report["seed_attempts"] == 1
    subprocess.run([*command[:-1], root / "short", "--refine-focal"], check=True)
    assert json.loads((root / "short/cameras.json").read_bytes())["focal_scale"] == 1
    manifest = root / "project.json"
    original = manifest.read_bytes()
    views[1]["metadata"]["model"] = "other"
    manifest.write_text(json.dumps(dict(schema=2, mode="object", views=views)))
    result = subprocess.run([*command, "--refine-focal"], capture_output=True)
    assert result.returncode != 0 and b"single camera profile" in result.stderr
    manifest.write_bytes(original)
    path = root / "observations.csv"
    path.write_text("\n".join(path.read_text().splitlines()[:-1]))
    result = subprocess.run(command, capture_output=True)
    assert result.returncode != 0 and b"Incomplete" in result.stderr and not command[-1].exists()
