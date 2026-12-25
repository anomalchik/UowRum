"""Known textured plane, four translated cameras and one unregistered view."""
import json
import math
import random
import statistics
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

from PIL import Image

exe = Path(sys.argv[1]).resolve()
w, h, focal, z = 155, 97, 140, 5
cx, cy = (w-1)/2, (h-1)/2


def run(*args, ok=True):
    r = subprocess.run([exe, *args], capture_output=True)
    if (r.returncode == 0) != ok:
        raise AssertionError((args, r.stdout, r.stderr))
    return r


def pfm(path, w=w, h=h):
    with path.open("rb") as f:
        assert f.readline() == b"Pf\n" and f.readline() == f"{w} {h}\n".encode()
        assert f.readline() == b"-1.0\n"
        data = struct.unpack(f"<{w*h}f", f.read())
    return [data[(h-1-y)*w:(h-y)*w] for y in range(h)]


def read_cloud(path):
    lines = path.read_text().splitlines()
    points = [list(map(float, s.split())) for s in lines[lines.index("end_header")+1:]]
    assert len(points) == int(lines[2].split()[-1])
    assert all(len(p) == 6 and all(map(math.isfinite, p)) for p in points)
    return points


with tempfile.TemporaryDirectory() as temp:
    root = Path(temp)
    views, cameras = [], []
    shifts = [0, 10, -10, 20, 0]
    rng = random.Random(805)
    texture = Image.frombytes("RGB", (w+64, h), bytes(rng.randrange(256) for _ in range((w+64)*h*3)))
    for i, shift in enumerate(shifts):
        name, mask = f"img{i}.png", f"mask{i}.png"
        texture.crop((32+shift, 0, 32+shift+w, h)).save(root / name)
        m = Image.new("L", (w, h), 255)
        m.paste(0, (0, 0, 30, h))
        m.save(root / mask)
        views.append(dict(photo=name, mask=mask, width=w, height=h, metadata=dict(orientation=1)))
        cameras.append(dict(frame=i+1, registered=i<4, file=name, width=w, height=h,
                            fx=focal, fy=focal, cx=cx, cy=cy, R=[0,-1,0,1,0,0,0,0,1],
                            t=[-shift*z/focal,0,1]))
    (root / "project.json").write_text(json.dumps(dict(schema=2, mode="object", views=views)))
    coords = [(x, y) for x in range(56, 125, 10) for y in range(18, 82, 10)]
    doc = dict(schema=1, cameras=cameras, points=len(coords))
    (root / "cameras.json").write_text(json.dumps(doc))
    with (root / "sparse.ply").open("w") as cloud, (root / "tracks.csv").open("w") as tracks:
        cloud.write(f"ply\nformat ascii 1.0\nelement vertex {len(coords)}\n"
                    "property double x\nproperty double y\nproperty double z\n"
                    "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n")
        tracks.write("point,frame,feature,x,y\n")
        for n, (x, y) in enumerate(coords):
            cloud.write(f"{(y-cy)*z/focal} {(cx-x)*z/focal} {z-1} 0 0 0\n")
            for i, shift in enumerate(shifts[:4]):
                tracks.write(f"{n},{i+1},{n},{x-shift},{y}\n")

    out = root / "view"
    run("depth", root, root, "1", out, "--use-masks")
    run("depth", root, root, "1", out, ok=False)
    run("depth", root, root, "5", root / "missing", ok=False)
    meta = json.loads((out / "depth.json").read_bytes())
    assert sorted(meta["sources"]) == [2, 3, 4] and meta["near"] < z < meta["far"]
    depth, score = pfm(out / "depth.pfm"), pfm(out / "confidence.pfm")
    assert all(row[x] == 0 for row in depth for x in range(30))
    good = [(x,y) for y in range(h) for x in range(w) if depth[y][x]]
    assert len(good) == meta["valid"] and len(good) > 7000
    assert all(0.8 <= score[y][x] <= 1 for x,y in good)
    assert statistics.median(abs(depth[y][x]-z) for x,y in good) < 0.005
    with Image.open(out / "depth.png") as preview:
        assert preview.size == (w,h) and preview.getpixel((10,50))[3] == 0
    vertices = read_cloud(out / "view.ply")
    assert len(vertices) == len(good)
    for (x,y), p in zip(good, vertices):
        assert abs(p[0] - (y-cy)*depth[y][x]/focal) < 1e-5
        assert abs(p[1] + (x-cx)*depth[y][x]/focal) < 1e-5
        assert abs(p[2] + 1 - depth[y][x]) < 1e-5
        assert tuple(p[3:]) == texture.getpixel((32+x,y))
    dense = root / "dense"
    run("dense", root, root, dense)
    run("dense", root, root, dense, ok=False)
    report = json.loads((dense / "dense.json").read_bytes())
    assert report["maps"] == 4 and report["skipped"][0]["frame"] == 5
    fused = read_cloud(dense / "dense.ply")
    assert report["points"] == len(fused) and len(fused) > 8000
    assert sum(abs(p[2]-4) < 0.02 for p in fused) > 0.99*len(fused)
    # With only two sources, the detail mode requires agreement of both.
    track_file = root / "tracks.csv"
    original_tracks = track_file.read_bytes()
    track_file.write_text("\n".join(row for row in track_file.read_text().splitlines()
                                    if row.split(",")[1] != "4"))
    run("depth", root, root, "1", root / "two-standard", ok=False)
    run("dense", root, root, root / "two", "--detail", "--use-masks")
    two = json.loads((root / "two/frame-1/depth.json").read_bytes())
    assert sorted(two["sources"]) == [2, 3] and two["detail"]
    assert json.loads((root / "two/dense.json").read_bytes())["maps"] == 3
    two_tracks = track_file.read_text()
    for common in (5, 6):
        track_file.write_text("\n".join(row for row in two_tracks.splitlines()
                                        if row.split(",")[1] != "3" or int(row.split(",")[0]) < common))
        run("depth", root, root, "1", root / f"weak-{common}", "--detail", ok=common==6)
    track_file.write_text(two_tracks)
    # Upscale the same scene. Use odd dimensions to test the pyramid coordinates.
    scale = 5
    for view, cam in zip(views, cameras):
        for key in ("photo", "mask"):
            image = root / view[key]
            with Image.open(image) as src:
                larger = src.resize((w*scale,h*scale), Image.Resampling.NEAREST)
            larger.save(image)
        for item in (cam,view):
            item.update(width=w*scale,height=h*scale)
        cam.update(fx=focal*scale,fy=focal*scale,cx=(cx+.5)*scale-.5,cy=(cy+.5)*scale-.5)
    (root / "project.json").write_text(json.dumps(dict(schema=2, mode="object", views=views)))
    (root / "cameras.json").write_text(json.dumps(doc))
    high = root / "high"
    run("depth", root, root, "1", high, "--detail", "--use-masks")
    info = json.loads((high / "depth.json").read_bytes())
    assert info["refinement_planes"] == 25 and info["fallback_planes"] == 191
    high_depth = pfm(high / "depth.pfm", w*scale,h*scale)
    assert all(not any(row[:30*scale]) for row in high_depth)
    errors = [abs(value-z) for row in high_depth for value in row if value]
    assert len(errors)>150000 and statistics.median(errors)<0.005
    angled = root / "high-slanted"
    run("depth", root, root, "1", angled, "--slanted", "--slanted", ok=False)
    run("depth", root, root, "1", angled, "--slanted", "--detail", "--use-masks")
    info = json.loads((angled / "depth.json").read_bytes())
    assert info["slanted"] and info["detail"] and len(info["sources"]) == 2
    refined = pfm(angled / "depth.pfm", w*scale,h*scale)
    assert all(not any(row[:30*scale]) for row in refined)
    errors = [abs(value-z) for row in refined for value in row if value]
    assert len(errors)>150000 and statistics.median(errors)<0.005
    track_file.write_bytes(original_tracks)
    Image.new("RGB", (w*scale,h*scale), "gray").save(root / "img0.png")
    assert b"No reliable depths" in run("depth", root, root, "1", root / "flat", ok=False).stderr
    cameras[0]["file"] = "different.png"
    (root / "cameras.json").write_text(json.dumps(doc))
    assert b"order" in run("depth", root, root, "1", root / "bad", ok=False).stderr
