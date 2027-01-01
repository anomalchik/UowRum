"""Compare plane sweep and local slope refinement against analytic ray hits."""
import json
import math
import statistics
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

from PIL import Image
from uow_file import write_project

w, h, f = 320, 140, 335
cx, cy = (w-1)/2, (h-1)/2
offsets = [0, -.9, .9, 1.35]


def hit(x, offset):
    # X = offset + u Z; X² + (Z-5)² = 1.
    u = (x-cx)/f
    a, b, c = 1+u*u, 5-u*offset, 24+offset*offset
    return (b-math.sqrt(b*b-a*c))/a if b*b > a*c else 0


def scene(root, masked):
    views, cameras = [], []
    for i, offset in enumerate(offsets):
        photo, mask = f"{i}.png", f"mask{i}.png"
        im, m = Image.new("L", (w,h)), Image.new("L", (w,h))
        for x in range(w):
            z = hit(x, offset)
            if not z:
                continue
            s = math.atan2(offset+(x-cx)*z/f, 5-z)
            for y in range(h):
                t = (y-cy)*z/f
                value = 128 + 39*math.sin(74*s+45*t) + 37*math.cos(43*s-86*t) + 38*math.sin(112*s-23*t)
                im.putpixel((x,y), round(value))
                # A masked band in the reference must remain empty after refinement.
                if not masked or i or not 63 <= y < 70:
                    m.putpixel((x,y), 255)
        im.convert("RGB").save(root/photo)
        m.save(root/mask)
        views.append(dict(photo=photo, mask=mask, width=w, height=h, metadata=dict(orientation=1)))
        cameras.append(dict(frame=i+1, registered=True, file=photo, width=w, height=h,
                            fx=f, fy=f, cx=cx, cy=cy, R=[1,0,0,0,1,0,0,0,1], t=[-offset,0,0]))
    points = [(math.sin(a/10), y/10, 5-math.cos(a/10))
              for a in range(-9,10) for y in (-4,2,4)]
    write_project(root,dict(schema=2, mode="object", views=views))
    (root/"cameras.json").write_text(json.dumps(dict(schema=1, cameras=cameras, points=len(points))))
    with (root/"sparse.ply").open("w") as ply, (root/"tracks.csv").open("w") as tracks:
        ply.write(f"ply\nformat ascii 1.0\nelement vertex {len(points)}\n"
                  "property double x\nproperty double y\nproperty double z\n"
                  "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n")
        tracks.write("point,frame,feature,x,y\n")
        for n,(x,y,z) in enumerate(points):
            ply.write(f"{x} {y} {z} 0 0 0\n")
            for i,offset in enumerate(offsets):
                if not 0 <= cx+f*(x-offset)/z < w:
                    continue
                tracks.write(f"{n},{i+1},{n},{cx+f*(x-offset)/z},{cy+f*y/z}\n")


def evaluate(root, slanted, masked, patchmatch=False):
    out = root/("patch" if patchmatch else "slope" if slanted else "base")
    cmd = [sys.argv[1], "depth", root, root, "1", out, "--use-masks"]
    if patchmatch:
        cmd.append("--patchmatch")
    subprocess.run(cmd + (["--slanted"] if slanted else []), check=True)
    meta = json.loads((out/"depth.json").read_bytes())
    assert meta["slanted"] == slanted and meta["patchmatch"] == patchmatch
    with (out/"depth.pfm").open("rb") as data:
        assert data.readline() == b"Pf\n" and data.readline() == f"{w} {h}\n".encode()
        assert data.readline() == b"-1.0\n"
        depth = struct.unpack(f"<{w*h}f", data.read())
    errors, edge, correct = [], 0, 0
    for i,z in enumerate(depth):
        x = i % w
        truth = hit(x, 0)
        if not truth or (masked and 63 <= h-1-i//w < 70):
            assert not z
            continue
        if z:
            errors.append(abs(z-truth))
        if 50 < abs(x-cx) < 65:
            edge += 1
            correct += abs(z-truth) < .025
    print(out.name, "median Z error", statistics.median(errors), "edge coverage", correct/edge,
          "outliers", sum(e>.05 for e in errors))
    return statistics.median(errors), correct/edge, sum(e>.05 for e in errors)


def check_hull(root):
    # Real cylinder samples, an exterior point, an interior point and a point
    # outside every image. The reference mask alone has a horizontal gap.
    surface = [f"{math.sin(a/10)} 0 {5-math.cos(a/10)} 7 8 9" for a in range(-12,13)]
    keep = surface + ["0 0 5 4 5 6", "100 0 5 1 2 3"]
    points = keep + ["1.4 0 5 10 11 12", "-1.4 0 5 13 14 15"]
    header = (root/"sparse.ply").read_text().splitlines()[:10]
    header[2] = f"element vertex {len(points)}"
    source = root/"dense.ply"
    original = ("\n".join(header+points)+"\n").encode()
    source.write_bytes(original)
    out = root/"hull"
    cmd = [sys.argv[1], "filter-hull", root, root, root, out]
    assert subprocess.run(cmd, capture_output=True).returncode != 0
    cmd.append("--use-masks")
    subprocess.run(cmd, check=True)
    report = json.loads((out/"hull.json").read_bytes())
    assert report["input"] == len(points) and report["kept"] == len(keep)
    assert report["untested"] == 1
    result = (out/"dense.ply").read_text().splitlines()
    assert int(result[2].split()[-1]) == len(keep) and result[10:] == keep
    assert subprocess.run(cmd, capture_output=True).returncode != 0
    assert source.read_bytes() == original
    cmd[-2] = root/"bad-header"
    source.write_bytes(original.replace(b"vertex 29", b"vertex 29 extra"))
    assert subprocess.run(cmd, capture_output=True).returncode != 0
    source.write_bytes(original)
    pack(root,masked=range(1,len(offsets)))
    assert subprocess.run(cmd, capture_output=True).returncode != 0


def pack(root,masked=range(len(offsets))):
    write_project(root,dict(schema=2,mode="object",views=[dict(photo=f"{i}.png",width=w,height=h,metadata=dict(orientation=1),
                  **(dict(mask=f"mask{i}.png") if i in masked else {})) for i in range(len(offsets))]))


def check_gaps(root):
    # Remove a strip of measured depths on a known cylinder. Also hide part
    # of the strip in one source: a single remaining match is insufficient.
    folder = root/"patch"
    meta = json.loads((folder/"depth.json").read_bytes())
    path = folder/"depth.pfm"
    header = f"Pf\n{w} {h}\n-1.0\n".encode()
    values = list(struct.unpack(f"<{w*h}f", path.read_bytes()[len(header):]))
    for y in range(20,120):
        for x in range(149,171):
            values[(h-1-y)*w+x] = 0
    original = header+struct.pack(f"<{w*h}f", *values)
    path.write_bytes(original)
    src = root/f"{meta['sources'][0]-1}.png"
    with Image.open(src) as image:
        image.paste((100,100,100), (0,21,w,50))
        image.save(src)
    pack(root)
    cmd = [sys.argv[1],"refine-gaps",root,root,folder,root/"gaps"]
    assert subprocess.run(cmd,capture_output=True).returncode != 0
    subprocess.run(cmd+["--use-masks"],check=True)
    assert subprocess.run(cmd+["--use-masks"],capture_output=True).returncode != 0
    assert path.read_bytes() == original
    rows = (root/"gaps/additional.ply").read_text().splitlines()
    stats = json.loads((root/"gaps/gaps.json").read_bytes())
    assert int(rows[2].split()[-1]) == stats["points"] == len(rows)-10
    errors = []
    for row in rows[10:]:
        X,Y,Z = map(float,row.split()[:3])
        x,y = round(cx+f*X/Z),round(cy+f*Y/Z)
        assert not values[(h-1-y)*w+x] and not 63<=y<70
        if 149<=x<171 and 20<=y<120:
            assert not 30<=y<41
            errors.append(abs(hit(x,0)-Z))
    print("Recovered cylinder samples",len(errors))
    assert len(errors)>200 and statistics.median(errors)<.01
    assert sum(e>.025 for e in errors)<.02*len(errors)
    # Two identical input rows exercise preservation of the original cloud.
    # One is also a candidate; both must remain, without a third copy.
    dense = root/"series"
    dense.mkdir()
    header_rows = rows[:10]
    header_rows[2] = "element vertex 2"
    source = ("\n".join(header_rows+[rows[10]]*2)+"\n").encode()
    (dense/"dense.ply").write_bytes(source)
    (dense/"dense.json").write_text(json.dumps(dict(schema=1,maps=3,points=2,
                                                    detail=False,use_masks=True)))
    for i in range(3):
        frame = dense/f"frame-{i+1}"
        frame.mkdir()
        info = dict(meta,reference=i+1,t=[-offsets[i],0,0],
                    sources=[j+1 for j in range(3) if j!=i])
        (frame/"depth.json").write_text(json.dumps(info))
        # Other views have no gaps. A nearer surface does not vote against
        # an occluded candidate.
        (frame/"depth.pfm").write_bytes(original if not i else header+struct.pack("<f",3.)*(w*h))
    output = root/"merged"
    series = [sys.argv[1],"refine-series",root,root,dense,output,"--use-masks"]
    for options in (["--limit","0"],["--limit","1","--limit","2"],["--bad"]):
        assert subprocess.run(series+options,capture_output=True).returncode != 0
    subprocess.run(series+["--limit","1"],check=True)
    assert subprocess.run(series,capture_output=True).returncode != 0
    assert (dense/"dense.ply").read_bytes()==source
    report = json.loads((output/"refinement.json").read_bytes())
    assert [item["frame"] for item in report["selected"]]==[1]
    assert report["candidates"]==stats["points"] and report["near_input"]>=1
    assert report["added"]>100 and report["verified_poses"]==3
    merged = (output/"dense.ply").read_text().splitlines()
    assert merged[10:12]==[rows[10]]*2
    assert int(merged[2].split()[-1])==report["points"]==len(merged)-10
    assert report["added"]+report["near_added"]+report["near_input"]+report["conflicts"]==report["candidates"]
    xyz = [tuple(map(float,line.split()[:3])) for line in merged[10:]]
    for i in range(2,len(xyz)):
        assert all(math.dist(xyz[i],p)>report["radius"] for p in xyz[:i])
    # Replay the first observation under a second frame id. Both generate
    # the same candidates; only one copy should survive the merge.
    poses = json.loads((root/"cameras.json").read_bytes())
    poses["cameras"][3].update(t=[0,0,0])
    (root/"cameras.json").write_text(json.dumps(poses))
    for prefix in ("","mask"):
        (root/f"{prefix}3.png").write_bytes((root/f"{prefix}0.png").read_bytes())
    pack(root)
    duplicate = dense/"frame-4"
    duplicate.mkdir()
    (duplicate/"depth.json").write_text(json.dumps(dict(meta,reference=4,sources=[2,3])))
    (duplicate/"depth.pfm").write_bytes(original)
    summary = json.loads((dense/"dense.json").read_bytes())
    summary["maps"]=4
    (dense/"dense.json").write_text(json.dumps(summary))
    subprocess.run(series[:5]+[root/"twice","--use-masks"],check=True)
    twice = json.loads((root/"twice/refinement.json").read_bytes())
    assert twice["candidates"]==2*stats["points"] and twice["near_added"]>=report["added"]
    assert (root/"twice/dense.ply").read_bytes()==(output/"dense.ply").read_bytes()
    for i in (2,3):
        (dense/f"frame-{i}/depth.pfm").write_bytes(header+struct.pack("<f",6.)*(w*h))
    subprocess.run(series[:5]+[root/"conflicts","--use-masks"],check=True)
    rejected = json.loads((root/"conflicts/refinement.json").read_bytes())
    assert rejected["conflicts"]==2*stats["points"] and rejected["added"]==0
    scene(root,True)
    meta["t"] = [0,1,0]
    (folder/"depth.json").write_text(json.dumps(meta))
    assert subprocess.run(cmd[:-1]+[root/"wrong","--use-masks"],capture_output=True).returncode != 0


for masked in (False, True):
    with tempfile.TemporaryDirectory() as temp:
        root = Path(temp)
        scene(root, masked)
        baseline = evaluate(root, False, masked)
        refined = evaluate(root, True, masked)
        patch = evaluate(root, False, masked, True)
        assert patch[0] < .003 and patch[1] > baseline[1]+.20
        assert patch[2] <= baseline[2]+20
        if not masked:
            subprocess.run([sys.argv[1], "depth", root, root, "1", root/"repeat",
                            "--use-masks", "--patchmatch"], check=True)
            for file in ("depth.pfm", "confidence.pfm"):
                assert (root/"patch"/file).read_bytes() == (root/"repeat"/file).read_bytes()
        assert refined[0] < .003 and refined[1] > baseline[1]+.07
        assert refined[2] <= baseline[2]+20 and refined[2] < 150
        if masked:
            check_gaps(root)
            check_hull(root)
