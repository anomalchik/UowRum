"""Known stepped surface, an open slot, block seams and binary mesh output."""
import json
import math
import statistics
import struct
import subprocess
import sys
import tempfile
import zlib
from pathlib import Path
from uow_file import write_project


def run(name, *extra, ok=True, sparse=False):
    r = subprocess.run([sys.argv[1], "mesh", root, root, dense, root/name, *extra],
                       capture_output=True)
    assert (r.returncode == 0) == ok, (name, r.stderr)
    if not ok:
        return
    report = json.loads((root/name/"mesh.json").read_bytes())
    with (root/name/"mesh.ply").open("rb") as f:
        assert f.readline() == b"ply\n" and f.readline() == b"format binary_little_endian 1.0\n"
        n = int(f.readline().split()[-1])
        for _ in range(6):
            assert f.readline().startswith(b"property ")
        m = int(f.readline().split()[-1])
        assert f.readline() == b"property list uchar int vertex_indices\n"
        assert f.readline() == b"end_header\n"
        assert n == report["vertices"] and m == report["faces"]
        vertices = list(struct.iter_unpack("<fffBBB", f.read(n*15)))
        faces = list(struct.iter_unpack("<Biii", f.read()))
    assert len(faces) == m and n > 500
    allowed = {(13,147,209)}
    if "--photo-colors" in extra:
        allowed.add((50,60,70))
    assert all(v[3:] in allowed and all(map(math.isfinite, v)) for v in vertices)
    assert len(set(vertices)) == n
    edges = {}
    used = set()
    for size, a, b, c in faces:
        assert size == 3 and len({a,b,c}) == 3 and min(a,b,c) >= 0 and max(a,b,c) < n
        used.update([a,b,c])
        for i,j in [(a,b),(b,c),(c,a)]:
            assert (i,j) not in edges
            edges[i,j] = True
        p,q,r = (vertices[i] for i in (a,b,c))
        nz = (q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0])
        assert nz < 0, "faces should point toward the observing cameras"
    assert len(used) == n
    # No boundary edges inside a smooth patch, including tile boundaries.
    for i,j in edges:
        if (j,i) not in edges:
            x,y = vertices[i][:2]
            assert abs(x) < .14 or abs(x) > .58 or abs(y) > .33 or (
                sparse and math.hypot(x+.4,y)<.16), (x,y)
    assert min(abs(v[0]) for v in vertices) > .03
    return report, vertices


with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    dense = root/"dense"
    dense.mkdir()
    views, cameras, points = [], [], []
    w,h = 181,121
    k = dict(width=w,height=h,fx=400,fy=400,cx=90,cy=60)
    for ix in range(-70,71):
        if abs(ix)<10:
            continue
        z = 3.97 if abs(ix-40)<=5 else 4.
        for iy in range(-45,46):
            points.append((ix/100,iy/100,z))
    for i in range(2):
        file = f"{i}.png"
        (root/file).write_bytes(b"not read")
        views.append(dict(photo=file,width=w,height=h,metadata=dict(orientation=1)))
        pose = dict(R=[1,0,0,0,1,0,0,0,1],t=[i*.04,0,0])
        cameras.append(dict(frame=i+1,file=file,registered=True,**pose,**k))
        folder = dense/f"frame-{i+1}"
        folder.mkdir()
        info = dict(schema=1,reference=i+1,**pose,**k)
        (folder/"depth.json").write_text(json.dumps(info))
        zmap = [0.]*(w*h)
        for x,y,z in points:
            u,v = round((x+i*.04)*400/z+90),round(y*400/z+60)
            zmap[(h-1-v)*w+u] = z
        (folder/"depth.pfm").write_bytes(f"Pf\n{w} {h}\n-1.0\n".encode()+struct.pack(f"<{w*h}f",*zmap))
    write_project(root,dict(schema=2,mode="object",views=views))
    (root/"cameras.json").write_text(json.dumps(dict(schema=1,cameras=cameras)))
    (dense/"dense.json").write_text(json.dumps(dict(schema=1,points=len(points),maps=2,detail=False)))
    ply = (f"ply\nformat ascii 1.0\nelement vertex {len(points)}\n"
           "property double x\nproperty double y\nproperty double z\n"
           "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n")
    ply += "".join(f"{x} {y} {z} 13 147 209\n" for x,y,z in points)
    (dense/"dense.ply").write_bytes(ply.encode())
    for v in ("0","-1","nan","inf","1mm"):
        run("invalid","--voxel",v,ok=False)
    run("invalid","--min-faces","0",ok=False)
    report, vertices = run("fine","--voxel","0.01")
    assert report["components"] == 2 and report["verified_poses"] == 2
    top = [v[2] for v in vertices if abs(v[0]-.4)<.01]
    assert abs(statistics.median(top)-3.97) < .003
    run("fine",ok=False)
    auto, coarse = run("auto")
    assert abs(auto["voxel"]-.025)<1e-6 and len(coarse)<len(vertices)
    run("invalid","--adaptive","--adaptive",ok=False)
    run("invalid","--multiscale",ok=False)
    run("invalid","--adaptive","--multiscale","--multiscale",ok=False)
    multi=("--adaptive","--multiscale","--denoise","--relief")
    adapted, detail = run("adapted","--adaptive","--voxel",".025")
    assert not auto["adaptive"] and adapted["adaptive"] and adapted["components"]==2
    def height(points):
        return 4-statistics.median(v[2] for v in points if abs(v[0]-.4)<.015)
    print("Step height: expected .03, fixed",height(coarse),"adaptive",height(detail))
    assert .026<height(detail)<.033 and height(detail)>height(coarse)+.005
    run("invalid","--adaptive","--tsdf",ok=False)
    run("invalid","--tsdf-cache",root/"cache",ok=False)
    report, field=run("field","--tsdf","--voxel",".025","--tsdf-cache",root/"cache")
    assert report["tsdf"] and report["components"]==2 and not report["reused_batches"]
    assert .028<height(field)<.032 and all(abs(v[2]-4)<.0001 for v in field if v[0]<0)
    restored,_=run("restored","--tsdf","--voxel",".025","--tsdf-cache",root/"cache")
    assert restored["reused_batches"]==report["batches"]>0
    assert (root/"restored/mesh.ply").read_bytes()==(root/"field/mesh.ply").read_bytes()
    cached=next((root/"cache").glob("*/*.bin"))
    data=cached.read_bytes()
    cached.write_bytes(data[:-1])
    run("corrupt","--tsdf","--voxel",".025","--tsdf-cache",root/"cache",ok=False)
    assert not (root/"corrupt/mesh.ply").exists()
    # A change even to an unsupported depth pixel invalidates the batch.
    depth=folder/"depth.pfm"
    old=depth.read_bytes()
    depth.write_bytes(old[:-4]+struct.pack("<f",3.))
    changed,_=run("different","--tsdf","--voxel",".025","--tsdf-cache",root/"cache")
    assert not changed["reused_batches"]
    depth.write_bytes(old)
    run("invalid","--relief",ok=False)
    run("invalid","--adaptive","--relief","--relief",ok=False)
    raised, ridge=run("raised","--adaptive","--relief","--voxel",".025")
    print("Relief step height",height(ridge))
    assert raised["relief"] and not adapted["relief"] and .027<height(ridge)<.033
    def chunk(name,data):
        return struct.pack(">I",len(data))+name+data+struct.pack(">I",zlib.crc32(name+data))
    for i,view in enumerate(views):
        row = b"\0"+bytes((40+20*i,50+20*i,60+20*i))*w
        (root/view["photo"]).write_bytes(b"\x89PNG\r\n\x1a\n"+
            chunk(b"IHDR",struct.pack(">IIBBBBB",w,h,8,2,0,0,0))+
            chunk(b"IDAT",zlib.compress(row*h))+chunk(b"IEND",b""))
    write_project(root,dict(schema=2,mode="object",views=views))
    run("invalid","--photo-colors","--photo-colors",ok=False)
    paint, painted = run("paint","--photo-colors","--adaptive","--voxel",".025")
    assert paint["photo_colors"] and not adapted["photo_colors"]
    assert [v[:3] for v in painted]==[v[:3] for v in detail]
    assert len(painted)>paint["recolored"]==sum(v[3:]==(50,60,70) for v in painted)>len(painted)//2
    size=paint["faces"]*13
    assert (root/"paint/mesh.ply").read_bytes()[-size:]==(root/"adapted/mesh.ply").read_bytes()[-size:]
    refined = root/"refined"
    refined.mkdir()
    (refined/"dense.ply").write_bytes(ply.encode())
    (refined/"refinement.json").write_text(json.dumps(dict(schema=1,input=len(points),points=len(points))))
    repeat,_ = run("repeat","--refined",refined,"--voxel",".01")
    assert repeat["refined"] and (root/"repeat/mesh.ply").read_bytes()==(root/"fine/mesh.ply").read_bytes()
    assert (dense/"dense.ply").read_bytes()==ply.encode()
    run("invalid","--denoise","--denoise",ok=False)
    # Add small depth errors to the left plane, retaining the known step
    # on the right and the original reference depth maps.
    noisy = [(x,y,z+.012*math.sin(48*x)*math.cos(48*y) if x<0 else z) for x,y,z in points]
    (dense/"dense.ply").write_bytes((ply.split("end_header\n")[0]+"end_header\n"+"".join(
        f"{x} {y} {z} 13 147 209\n" for x,y,z in noisy)).encode())
    raw, before = run("noisy","--adaptive","--voxel",".025")
    filtered, after = run("clean","--denoise","--adaptive","--voxel",".025")
    assert filtered == dict(raw,denoise=True) and not raw["denoise"]
    def error(vs):
        return statistics.mean(abs(z-4) for x,y,z,*_ in vs if -.6<x<-.2 and abs(y)<.35)
    print("Plane error",error(before),error(after),"filtered height",height(after))
    assert error(after)<.8*error(before) and height(after)>.027
    _, textured = run("noisy-relief","--adaptive","--denoise","--relief","--voxel",".025")
    print("Relief plane error",error(textured))
    assert error(textured)<.00045 and height(textured)>.027
    report, fine_noise=run("fine_noise",*multi,"--voxel",".025")
    print("Multiscale plane error",error(fine_noise))
    assert report["multiscale"] and error(fine_noise)<.0007 and height(fine_noise)>.027
    assert max(math.dist(a[:3],b[:3]) for a,b in zip(before,after))<.00401
    # Shallow regularly spaced ribs, six grid steps per period. Compare
    # the fitted sinusoid rather than the noisiest peak and trough.
    def wave(y):
        return math.sin(2*math.pi*y/.15)
    (dense/"dense.ply").write_bytes((ply.split("end_header\n")[0]+"end_header\n"+"".join(
        f"{x} {y} {z+.009*wave(y)} 13 147 209\n" for x,y,z in points)).encode())
    def amplitude(vs):
        samples=[(wave(y),z-4) for x,y,z,*_ in vs if -.61<x<-.2 and abs(y)<.31]
        return sum(a*b for a,b in samples)/sum(a*a for a,b in samples)
    _, smooth=run("smooth","--adaptive","--denoise","--voxel",".025")
    _, ribs=run("ribs","--adaptive","--denoise","--relief","--voxel",".025")
    print("Rib amplitude: expected .009",amplitude(smooth),amplitude(ribs))
    assert amplitude(smooth)+.001<amplitude(ribs)<.0095
    _, fine_ribs=run("fine_ribs",*multi,"--voxel",".025")
    print("Multiscale amplitude",amplitude(fine_ribs))
    assert amplitude(ribs)<amplitude(fine_ribs)<.0095
    # A local sampling gap has observations on every side. The open slot
    # separating the two parts must still survive the wider fit.
    subset = [p for p in points if math.hypot(p[0]+.4,p[1])>.079]
    lines = ply.splitlines()[:10]
    lines[2] = f"element vertex {len(subset)}"
    (dense/"dense.ply").write_bytes(("\n".join(lines)+"\n"+"".join(
        f"{x} {y} {z} 13 147 209\n" for x,y,z in subset)).encode())
    (dense/"dense.json").write_text(json.dumps(dict(schema=1,points=len(subset),maps=2,detail=False)))
    _, fixed = run("missing",sparse=True)
    filled, local = run("supported","--adaptive",sparse=True)
    def nearest(points):
        return min(math.hypot(x+.4,y) for x,y,*_ in points)
    print("Distance to missing strip center",nearest(fixed),nearest(local))
    assert filled["components"]==2 and nearest(fixed)>.015 and nearest(local)<.005
    kept, narrow=run("narrow","--adaptive","--relief",sparse=True)
    assert kept["components"]==2 and nearest(narrow)<.005
    kept, narrow=run("multiscale",*multi,sparse=True)
    assert kept["components"]==2 and nearest(narrow)<.005
    (folder/"depth.json").write_text(json.dumps(dict(info,t=[2,0,0])))
    run("changed",ok=False)
