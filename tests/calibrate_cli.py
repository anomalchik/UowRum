"""Recover radial distortion and focal variation from known 3D tracks."""
import json
import math
from pathlib import Path
import random
import statistics
import subprocess
import sys
import tempfile

from PIL import Image, ImageDraw
from uow_file import read_project, write_project


def run(source, dest, ok=True):
    r = subprocess.run([sys.argv[1], "calibrate", source, source, dest], capture_output=True)
    assert (r.returncode == 0) == ok, r.stderr


with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    w, h, f = 800, 600, 540
    cx, cy = (w-1)/2, (h-1)/2
    rng = random.Random(492)
    views, cameras, points, tracks = [], [], [], []
    mask = Image.new("L", (w,h))
    ImageDraw.Draw(mask).rectangle((50,35,732,570),fill=255)
    mask.save(root/"mask.png")
    for j in range(12):
        name = f"raw{j}.png"
        mask.convert("RGB").save(root/name)
        views.append(dict(photo=name, mask="mask.png", width=w, height=h, metadata=dict(orientation=1)))
        angle = (j-5.5)*.068
        c,s = math.cos(angle),math.sin(angle)
        cameras.append(dict(frame=j+1, file=name, registered=True, width=w,height=h,
                            fx=f,fy=f,cx=cx,cy=cy,R=[c,0,s,0,1,0,-s,0,c],
                            t=[-4*s,.32*math.sin(j),4-4*c]))
    for _ in range(900):
        x,y,z = rng.uniform(-2.6,2.6),rng.uniform(-1.9,1.9),rng.uniform(3,5)
        measurements = []
        for j,cam in enumerate(cameras):
            c,s = cam["R"][0],cam["R"][2]
            tx,ty,tz = cam["t"]
            depth = -s*x+c*z+tz
            a,b = (c*x+s*z+tx)/depth,(y+ty)/depth
            d = a*a+b*b
            scale = f*math.exp(.009*math.sin(j*1.7))*(1+.045*d-.085*d*d)
            u,v = cx+a*scale,cy+b*scale
            if 5<u<w-5 and 5<v<h-5:
                measurements.append(f"{len(points)},{j+1},{len(points)},{u},{v}\n")
        if len(measurements)>=5:
            tracks.extend(measurements)
            points.append(f"{x} {y} {z} 10 20 30\n")
    views.append(dict(views[0],photo="unused.png"))
    mask.convert("RGB").save(root/"unused.png")
    cameras.append(dict(frame=13,file="unused.png",registered=False,width=w,height=h,fx=f,fy=f,cx=cx,cy=cy))
    write_project(root,dict(schema=2,mode="object",views=views))
    (root/"cameras.json").write_text(json.dumps(dict(schema=1,seed=[1,2],points=len(points),cameras=cameras)))
    header = (f"ply\nformat ascii 1.0\nelement vertex {len(points)}\nproperty double x\n"
              "property double y\nproperty double z\nproperty uchar red\nproperty uchar green\n"
              "property uchar blue\nend_header\n")
    (root/"sparse.ply").write_text(header+"".join(points))
    csv = root/"tracks.csv"
    csv.write_text("point,frame,feature,x,y\n"+"".join(tracks))
    originals = {p:p.read_bytes() for p in root.iterdir() if p.is_file()}
    dest = root/"rectified"
    run(root,dest)
    result = json.loads((dest/"cameras.json").read_bytes())
    cal = result["calibration"]
    assert not result["cameras"][-1]["registered"] and cal["log_focal_offsets"][-1]==0
    print(cal)
    assert abs(cal["k1"]-.045)<.005 and abs(cal["k2"]+.085)<.005
    assert cal["cost_after"]<.02*cal["cost_before"]
    assert statistics.pstdev(cal["log_focal_offsets"])>.004
    assert result["median_raw_error_px"]<.05
    new = read_project(dest)["views"]
    assert len(new)==len(views)
    for view,cam in zip(new,result["cameras"]):
        assert Path(view["photo"]).name==cam["file"]
        with Image.open(dest/view["photo"]) as photo, Image.open(dest/view["mask"]) as m:
            assert photo.size==m.size==(w,h)
            assert photo.getchannel(0).tobytes()==m.tobytes()!=mask.tobytes()
    xyz = [list(map(float,line.split()[:3])) for line in (dest/"sparse.ply").read_text().splitlines()[10:]]
    errors = []
    for line in (dest/"tracks.csv").read_text().splitlines()[1:]:
        i,j,_,u,v = line.split(",")
        cam = result["cameras"][int(j)-1]
        r = cam["R"]
        a,b,c = [sum(x*y for x,y in zip(r[l*3:l*3+3],xyz[int(i)]))+cam["t"][l] for l in range(3)]
        errors.append(math.hypot(cx+cam["fx"]*a/c-float(u),cy+cam["fy"]*b/c-float(v)))
    assert len(errors)==len(tracks) and statistics.median(errors)<.05
    assert all(p.read_bytes()==data for p,data in originals.items())
    run(root,dest,False)
    run(dest,root/"twice",False)
    csv.write_text(csv.read_text()+tracks[0])
    run(root,root/"duplicate",False)
