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
from uow_file import write_project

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
    write_project(root,dict(schema=2, mode="object", views=views))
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
    run("dense",root,root,root/"pm","--patchmatch","--patchmatch",ok=False)
    run("dense",root,root,root/"pm","--patchmatch","--use-masks")
    pm = json.loads((root/"pm/dense.json").read_bytes())
    assert pm["patchmatch"] and pm["maps"]==4
    pm_points = read_cloud(root/"pm/dense.ply")
    assert len(pm_points)==pm["points"] and len(pm_points)>6000
    assert sum(abs(p[2]-4)<.02 for p in pm_points)>.99*len(pm_points)
    run("dense",root,root,root/"stereo","--side","800",ok=False)
    run("dense",root,root,root/"stereo","--stereo","--use-masks")
    stereo = json.loads((root/"stereo/dense.json").read_bytes())
    assert stereo["stereo"] and stereo["side"]==1600 and stereo["maps"]==4
    stereo_points = read_cloud(root/"stereo/dense.ply")
    assert len(stereo_points)>4000 and sum(abs(p[2]-4)<.02 for p in stereo_points)>.98*len(stereo_points)
    assert (root/"stereo/frame-1/normals.raw").stat().st_size==3*w*h
    # Every point needs more photographs than before, and a map uses fewer neighbours.
    run("dense",root,root,root/"strict","--stereo","--use-masks","--min-views","4")
    strict = json.loads((root/"strict/dense.json").read_bytes())
    assert 0<strict["points"]<=stereo["points"]
    run("dense",root,root,root/"narrow","--stereo","--use-masks","--sources","2","--rounds","1")
    assert all(len(json.loads((root/f"narrow/frame-{i}/depth.json").read_bytes())["sources"])==2 for i in range(1,5))
    run("filter-visibility",root,root,root/"pm",root/"verified")
    verified = json.loads((root/"verified/visibility.json").read_bytes())
    assert verified["verified_poses"]==4 and verified["kept"]>.99*pm["points"]
    # Identical weak texture at two brightness levels. Only the shadow
    # region should pass the adaptive contrast test. A flat strip stays empty.
    with tempfile.TemporaryDirectory() as other:
        dark = Path(other)
        for file in ("cameras.json","sparse.ply","tracks.csv"):
            (dark/file).write_bytes((root/file).read_bytes())
        noise = random.Random(37)
        weak = Image.frombytes("L",texture.size,bytes(20+noise.randrange(7) for _ in range((w+64)*h)))
        weak.paste(23,(0,0,32+60,h))
        weak.paste(weak.crop((32+110,0,w+64,h)).point(lambda x:x+100),(32+110,0))
        for view,shift in zip(views,shifts):
            weak.crop((32+shift,0,32+shift+w,h)).convert("RGB").save(dark/view["photo"])
            (dark/view["mask"]).write_bytes((root/view["mask"]).read_bytes())
        write_project(dark,dict(schema=2,mode="object",views=views))
        run("depth",dark,dark,"1",dark/"bad","--shadows","--shadows",ok=False)
        for name,args in [("base",[]),("lift",["--shadows"])]:
            run("depth",dark,dark,"1",dark/name,"--use-masks",*args)
            assert json.loads((dark/name/"depth.json").read_bytes())["shadows"]==bool(args)
            a = pfm(dark/name/"depth.pfm")
            samples = [row[x] for row in a for x in range(65,105) if row[x]>0]
            assert not any(row[x] for row in a for x in [*range(55),*range(115,w)])
            if args:
                assert len(samples)>2000 and statistics.median(abs(v-z) for v in samples)<.01
                for X,Y,Z,*rgb in read_cloud(dark/name/"view.ply"):
                    x,y = round(cx-Y*focal/(Z+1)),round(cy+X*focal/(Z+1))
                    assert rgb==[weak.getpixel((x+32,y))]*3
            else:
                assert not samples
        run("dense",dark,dark,dark/"dense","--shadows","--use-masks","--patchmatch")
        assert json.loads((dark/"dense/dense.json").read_bytes())["shadows"]
        dark_points=read_cloud(dark/"dense/dense.ply")
        assert len(dark_points)>1000 and sum(abs(p[2]-4)<.02 for p in dark_points)>.99*len(dark_points)
    # A nearer half-plane hides a different strip of background in each view.
    # Its disparity is 11/10 of the background disparity. Keep the silhouette
    # continuous across the step so that the mask cannot reveal the boundary.
    with tempfile.TemporaryDirectory() as other:
        step = Path(other)
        for file in ("cameras.json","sparse.ply","tracks.csv"):
            (step/file).write_bytes((root/file).read_bytes())
        front = Image.frombytes("RGB", texture.size, bytes(rng.randrange(256) for _ in range((w+64)*h*3)))
        for i,shift in enumerate(shifts):
            im = texture.crop((32+shift,0,32+shift+w,h))
            disparity = shift*11//10
            im.paste(front.crop((32+80,0,32+w+disparity,h)),(80-disparity,0))
            im.save(step/views[i]["photo"])
            Image.new("L",(w,h),255).save(step/views[i]["mask"])
        write_project(step,dict(schema=2,mode="object",views=views))
        run("depth",step,step,"1",step/"result","--patchmatch","--use-masks")
        measured = pfm(step/"result/depth.pfm")
        for left,right,expected in ((50,77,z),(83,120,z*10/11)):
            region = [value for row in measured[6:-6] for value in row[left:right]]
            assert sum(abs(value-expected)<.025 for value in region)>.95*len(region)
    run("depth", root, root, "1", root/"no-masks", "--guide-depth", ok=False)
    run("dense",root,root,root/"no-dense-masks","--guide-depth",ok=False)
    assert not (root/"no-dense-masks").exists()
    # A period of three pixels produces a second depth peak at disparity 35
    # for a true shift of 32. Two side silhouettes constrain world Z to 4.
    with tempfile.TemporaryDirectory() as other:
        scene = Path(other)
        shifted, poses = [], []
        pattern = Image.new("RGB", (w+128,h))
        for y in range(h):
            for x in range(w+128):
                v = (20,120,240)[(x+y*y)%3] if y < 65 else rng.randrange(256)
                pattern.putpixel((x,y), (v,v,v))
        for i,shift in enumerate((0,32,-32,64,0,0)):
            photo,mask = f"p{i}.png",f"m{i}.png"
            pattern.crop((64+shift,0,64+shift+w,h)).save(scene/photo)
            m = Image.new("L",(w,h),255 if i<4 else 0)
            cam = dict(cameras[0],frame=i+1,file=photo,t=[-shift*z/focal,0,1])
            if i>=4:
                sign = 1 if i==4 else -1
                cam.update(R=[0,0,sign,1,0,0,0,sign,0],t=[-4*sign,0,6])
                m.paste(255,(76,0,79,h))
            m.save(scene/mask)
            poses.append(cam)
            shifted.append(dict(views[0],photo=photo,mask=mask))
        write_project(scene,dict(schema=2,mode="object",views=shifted))
        (scene/"cameras.json").write_text(json.dumps(dict(doc,cameras=poses)))
        (scene/"sparse.ply").write_bytes((root/"sparse.ply").read_bytes())
        with (scene/"tracks.csv").open("w") as tracks:
            tracks.write("point,frame,feature,x,y\n")
            for n,(x,y) in enumerate(coords):
                for i,shift in enumerate((0,32,-32,64)):
                    if 0 <= x-shift < w:
                        tracks.write(f"{n},{i+1},{n},{x-shift},{y}\n")
        for mode in ("plain","guided","one-side"):
            if mode=="one-side":
                Image.new("L",(w,h),255).save(scene/"m5.png")
                write_project(scene,dict(schema=2,mode="object",views=shifted))
            dest = scene/mode
            options = [] if mode=="plain" else ["--guide-depth"]
            run("depth",scene,scene,"1",dest,"--use-masks",*options)
            meta = json.loads((dest/"depth.json").read_bytes())
            samples = pfm(dest/"depth.pfm")
            recovered = [row[x] for row in samples[6:60] for x in range(72,110) if row[x]]
            print(mode,meta["ambiguous_pairs"],meta["guided_valid"],len(recovered))
            if mode=="guided":
                assert meta["guided_valid"] > 1000 and len(recovered)>1500
                assert max(abs(d-z) for d in recovered)<.01
                assert all(a==b for old,new in zip(plain,samples) for a,b in zip(old,new) if a)
            else:
                assert meta["guided_valid"]==0 and not recovered
            if mode=="plain":
                plain = samples
    # With only two sources, the detail mode requires agreement of both.
    track_file = root / "tracks.csv"
    original_tracks = track_file.read_bytes()
    track_file.write_text("\n".join(row for row in track_file.read_text().splitlines()
                                    if row.split(",")[1] != "4"))
    run("depth", root, root, "1", root / "two-standard", ok=False)
    run("dense", root, root, root / "two", "--detail", "--use-masks", "--guide-depth")
    two = json.loads((root / "two/frame-1/depth.json").read_bytes())
    assert sorted(two["sources"]) == [2, 3] and two["detail"]
    summary = json.loads((root / "two/dense.json").read_bytes())
    assert summary["maps"] == 3 and summary["guide_depth"] and two["guide_depth"]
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
    write_project(root,dict(schema=2, mode="object", views=views))
    (root / "cameras.json").write_text(json.dumps(doc))
    high = root / "high"
    # A coarse 640px map must sample the original 775px images on the
    # correct rays. Use a deliberately biased prior outside the missing strip.
    low = root/"low"
    track_file.write_bytes(original_tracks)
    run("depth",root,root,"1",low,"--use-masks")
    track_file.write_text(two_tracks)
    low_info = json.loads((low/"depth.json").read_bytes())
    lw,lh = low_info["width"],low_info["height"]
    assert lw==640 and lh<h*scale
    depth_file = low/"depth.pfm"
    header = f"Pf\n{lw} {lh}\n-1.0\n".encode()
    data = [0 if 300<=x<312 else z*1.02 for y in range(lh) for x in range(lw)]
    depth_file.write_bytes(header+struct.pack(f"<{lw*lh}f",*data))
    originals = [(root/view["photo"]).read_bytes() for view in views]
    native = Image.frombytes("L",((w+64)*scale,h*scale),rng.randbytes((w+64)*h*scale*scale))
    for view,shift in zip(views,shifts):
        left = (32+shift)*scale
        native.crop((left,0,left+w*scale,h*scale)).convert("RGB").save(root/view["photo"])
    write_project(root,dict(schema=2,mode="object",views=views))
    run("refine-gaps",root,root,low,root/"gaps","--use-masks")
    recovered = read_cloud(root/"gaps/additional.ply")
    print("Native resolution:",len(recovered))
    assert len(recovered)>500
    for X,Y,Z,*rgb in recovered:
        px = cx+(Y*-focal/(Z+1))
        assert 300 <= (px+.5)*lw/w < 312
    assert statistics.median(abs(p[2]-4) for p in recovered)<.01
    # Search each native pixel with an existing (2% biased) prior.
    region = root/"region"
    prior = depth_file.read_bytes()
    run("refine-region",root,root,low,region,"330","180","110","80","--use-masks")
    info = json.loads((region/"region.json").read_bytes())
    patch = read_cloud(region/"region.ply")
    assert info["region"]==[330,180,110,80] and len(patch)==info["points"]>1000
    assert len(patch)<=info["matched"]<=info["queries"]<110*80
    assert statistics.median(abs(p[2]-4) for p in patch)<.01
    pixels = set()
    for X,Y,Z,*rgb in patch:
        u = round((cx+.5-Y*focal/(Z+1))*scale-.5)
        v = round((cy+.5+X*focal/(Z+1))*scale-.5)
        assert 330<=u<440 and 180<=v<260 and not 300<=(u+.5)*lw/(w*scale)<312
        pixels.add((u,v))
    assert len(pixels)==len(patch) and depth_file.read_bytes()==prior
    # Native search inherits the map's contrast policy, including for
    # reverse confirmation. Missing metadata must keep the previous floor.
    weak = native.point(lambda v: 12+v//13)
    for view,shift in zip(views,shifts):
        left = (32+shift)*scale
        weak.crop((left,0,left+w*scale,h*scale)).convert("RGB").save(root/view["photo"])
    write_project(root,dict(schema=2,mode="object",views=views))
    sizes=[]
    for enabled in (False,True):
        settings=dict(low_info)
        settings.pop("shadows")
        if enabled:
            settings["shadows"]=True
        (low/"depth.json").write_text(json.dumps(settings))
        dest=root/f"weak-native-{enabled}"
        run("refine-region",root,root,low,dest,"330","180","110","80","--use-masks")
        assert json.loads((dest/"region.json").read_bytes())["shadows"]==enabled
        pts=read_cloud(dest/"region.ply")
        sizes.append(len(pts))
        if enabled:
            assert len(pts)>500 and statistics.median(abs(p[2]-4) for p in pts)<.01
    assert sizes[1]>2*sizes[0],sizes
    (low/"depth.json").write_text(json.dumps(low_info))
    for rect in [("-1","0","1","1"),("0","0","0","1"),("774","0","2","1"),
                 ("0","0","775","400"),("1","0","4294967295","1")]:
        run("refine-region",root,root,low,root/"invalid-region",*rect,"--use-masks",ok=False)
    depth_file.write_bytes(header+bytes(lw*lh*4))
    run("refine-gaps",root,root,low,root/"empty","--use-masks")
    assert json.loads((root/"empty/gaps.json").read_bytes())["points"]==0
    for view,original in zip(views,originals):
        (root/view["photo"]).write_bytes(original)
    write_project(root,dict(schema=2,mode="object",views=views))
    run("depth", root, root, "1", high, "--detail", "--use-masks")
    info = json.loads((high / "depth.json").read_bytes())
    assert info["refinement_planes"] == 25 and info["fallback_planes"] == 191
    high_depth = pfm(high / "depth.pfm", w*scale,h*scale)
    assert all(not any(row[:30*scale]) for row in high_depth)
    errors = [abs(value-z) for row in high_depth for value in row if value]
    assert len(errors)>150000 and statistics.median(errors)<0.005
    combined = root/"combined"
    run("depth",root,root,"1",combined,"--detail","--slanted","--patchmatch","--guide-depth","--use-masks")
    assert json.loads((combined/"depth.json").read_bytes())["patchmatch"]
    pm_depth = pfm(combined/"depth.pfm",w*scale,h*scale)
    assert all(not any(row[:30*scale]) for row in pm_depth)
    pm_errors = [abs(value-z) for row in pm_depth for value in row if value]
    assert len(pm_errors)>150000 and statistics.median(pm_errors)<.005
    angled = root / "high-slanted"
    run("depth", root, root, "1", angled, "--slanted", "--slanted", ok=False)
    run("depth", root, root, "1", angled, "--slanted", "--detail", "--use-masks", "--guide-depth")
    info = json.loads((angled / "depth.json").read_bytes())
    assert info["slanted"] and info["detail"] and info["guide_depth"] and len(info["sources"]) == 2
    refined = pfm(angled / "depth.pfm", w*scale,h*scale)
    assert all(not any(row[:30*scale]) for row in refined)
    errors = [abs(value-z) for row in refined for value in row if value]
    assert len(errors)>150000 and statistics.median(errors)<0.005
    track_file.write_bytes(original_tracks)
    Image.new("RGB", (w*scale,h*scale), "gray").save(root / "img0.png")
    write_project(root,dict(schema=2,mode="object",views=views))
    assert b"No reliable depths" in run("depth", root, root, "1", root / "flat", ok=False).stderr
    assert b"No reliable depths" in run("depth", root, root, "1", root/"flat-pm", "--patchmatch", ok=False).stderr
    cameras[0]["file"] = "different.png"
    (root / "cameras.json").write_text(json.dumps(doc))
    assert b"order" in run("depth", root, root, "1", root / "bad", ok=False).stderr
