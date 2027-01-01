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
from uow_file import write_project

exe = Path(sys.argv[1]).resolve()
with tempfile.TemporaryDirectory() as temp:
    root = Path(temp)
    views = []
    for i in range(3):
        name = f"{i}.png"
        Image.new("RGB", (720, 480), (31 + i, 83, 100)).save(root / name)
        views.append(dict(photo=name, width=720, height=480,
                          metadata=dict(orientation=1, equivalent_35mm=36)))
    write_project(root,dict(schema=2, mode="object", views=views))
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
    manifest = root / "project.uow"
    original = manifest.read_bytes()
    assert "mask_warnings" not in report
    result = subprocess.run([*command, "--check-masks"], capture_output=True)
    assert result.returncode != 0 and not command[-1].exists()
    result = subprocess.run([*command, "--guide-masks"], capture_output=True)
    assert result.returncode != 0 and not command[-1].exists()
    for i, view in enumerate(views):
        view["mask"] = f"mask{i}.png"
        Image.new("L", (720, 480), 0 if i == 1 else 255).save(root / view["mask"])
    write_project(manifest.parent,dict(schema=2, mode="object", views=views))
    skip = root / "exclude.csv"
    skip.write_text("frame1,frame2\n1,2\n")
    subprocess.run([*command[:-1], root / "checked", "--exclude-pairs", skip, "--check-masks"], check=True)
    checked = json.loads((root / "checked/cameras.json").read_bytes())
    assert checked["excluded_pairs"] == [[1, 2]] and checked["seed"] == [1, 3]
    assert checked["mask_warnings"] == 1
    assert [c["outside_mask"] for c in checked["cameras"]] == [0, 80, 0]
    Image.new("L", (720, 480), 255).save(root / views[1]["mask"])
    write_project(root,dict(schema=2, mode="object", views=views))
    subprocess.run([*command[:-1], root / "guided", "--guide-masks"], check=True)
    guided = json.loads((root / "guided/cameras.json").read_bytes())
    assert guided["mask_guided"] and guided["mask_warnings"] == guided["rejected_pairs"] == 0
    assert (root / "guided/rejected-pairs.csv").read_text().splitlines() == ["frame1,frame2"]
    for rows in ("2,1\n", "1,4\n", "1,2\n1,2\n", "1,2\n1,3\n2,3\n"):
        skip.write_text("frame1,frame2\n" + rows)
        result = subprocess.run([*command, "--exclude-pairs", skip], capture_output=True)
        assert result.returncode != 0 and not command[-1].exists()
    views[1]["metadata"]["model"] = "other"
    write_project(manifest.parent,dict(schema=2, mode="object", views=views))
    result = subprocess.run([*command, "--refine-focal"], capture_output=True)
    assert result.returncode != 0 and b"single camera profile" in result.stderr
    manifest.write_bytes(original)
    path = root / "observations.csv"
    path.write_text("\n".join(path.read_text().splitlines()[:-1]))
    result = subprocess.run(command, capture_output=True)
    assert result.returncode != 0 and b"Incomplete" in result.stderr and not command[-1].exists()

# Eight cameras around a cloud, photographed through a barrel lens.
with tempfile.TemporaryDirectory() as temp:
    root = Path(temp)
    rng = random.Random(7)
    points = [[rng.uniform(-2, 2), rng.uniform(-1.2, 1.2), rng.uniform(-1.5, 1.5)] for _ in range(400)]
    views, pixels = [], []
    for i in range(8):
        Image.new("RGB", (720, 480), (90, 83, 100)).save(root / f"{i}.png")
        views.append(dict(photo=f"{i}.png", width=720, height=480,
                          metadata=dict(orientation=1, equivalent_35mm=36, model="same")))
        angle = -.42 + .12*i
        seen = {}
        for j, (x, y, z) in enumerate(points):
            px = math.cos(angle)*x + math.sin(angle)*z
            pz = -math.sin(angle)*x + math.cos(angle)*z + 6
            u, v = px/pz, (y + .1*(i % 3))/pz
            stretch = 1 - .12*(u*u + v*v)
            a, b = 359.5 + 720*u*stretch, 239.5 + 720*v*stretch
            if 0 <= a < 719 and 0 <= b < 479:
                seen[j] = (a, b)
        pixels.append(seen)
    write_project(root,dict(schema=2, mode="object", views=views))
    with (root / "pairs.csv").open("w") as pairs, (root / "observations.csv").open("w") as obs:
        pairs.write("frame1,frame2,features1,features2,mutual,f_inliers,h_inliers,status\n")
        obs.write("frame1,frame2,id1,id2,x1,y1,x2,y2,f_inlier,h_inlier\n")
        for a in range(8):
            for b in range(a+1, 8):
                shared = sorted(pixels[a].keys() & pixels[b].keys())
                n = len(shared)
                pairs.write(f"{a+1},{b+1},400,400,{n},{n},0,EPIPOLAR_SUPPORT\n")
                for j in shared:
                    obs.write(f"{a+1},{b+1},{j},{j},{pixels[a][j][0]},{pixels[a][j][1]},{pixels[b][j][0]},{pixels[b][j][1]},1,0\n")
    reports = []
    for name, options in (("plain", []), ("lens", ["--calibrate"])):
        subprocess.run([exe, "align", root, root, root / name, *options], check=True)
        reports.append(json.loads((root / name / "cameras.json").read_bytes()))
    plain, lens = reports
    assert not plain["calibrated"] and lens["calibrated"]
    assert all(c["registered"] for c in lens["cameras"])
    print("median error", plain["median_error_px"], lens["median_error_px"], {k: lens["cameras"][0].get(k) for k in ("fx", "k1", "k2")})
    assert lens["median_error_px"] < .1 and lens["median_error_px"] < plain["median_error_px"]/3
    assert lens["cameras"][0]["k1"] != 0
