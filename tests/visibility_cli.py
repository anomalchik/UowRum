"""Free-space conflicts, occlusion, missing data and edge handling."""
import json
import struct
import subprocess
import sys
import tempfile
from pathlib import Path
from uow_file import write_project


def run(out, ok=True):
    result = subprocess.run([sys.argv[1], "filter-visibility", root, root, dense, out],
                            capture_output=True)
    assert (result.returncode == 0) == ok, (result.stdout, result.stderr)


with tempfile.TemporaryDirectory() as temp:
    root = Path(temp)
    dense = root/"input"
    dense.mkdir()
    views, cameras = [], []
    w, h = 71, 23
    intrinsics = dict(width=w, height=h, fx=40, fy=40, cx=35, cy=11)
    # Each case occupies a separate 3x3 patch. 5 = support, 6 = free space,
    # 4 = foreground occlusion. Negative entries denote isolated measurements.
    cases = [
        ([5,5,5,6,6], True),
        ([6,6,5,5,0], False),
        ([6,6,6,4,4], False),
        ([4,4,4,4,4], True),
        ([0,0,0,0,0], True),
        ([6,0,0,0,0], True),
        ([-6,-6,-6,0,0], True),
        ([5.08,5.08,5.08,0,0], True),
    ]
    vertices = [f"{(7*i+8-35)/8} -0.5 5 {i} 2 3" for i in range(len(cases))]
    untested = ["100 0 5 1 2 3", "0 0 -1 1 2 3"]
    for i in range(5):
        name = f"cam{i}.jpg"
        (root/name).write_bytes(b"not read")
        views.append(dict(photo=name,width=w,height=h,metadata=dict(orientation=1)))
        cameras.append(dict(frame=i+1,file=name,registered=True,**intrinsics,
                            R=[1,0,0,0,1,0,0,0,1],t=[-i/8,0,0]))
        folder = dense/f"frame-{i+1}"
        folder.mkdir()
        info = dict(schema=1,reference=i+1,**intrinsics)
        if i:
            info.update(R=cameras[-1]["R"], t=cameras[-1]["t"])
        (folder/"depth.json").write_text(json.dumps(info))
        z = [0.]*(w*h)
        for j,(measurements,_) in enumerate(cases):
            v = measurements[i]
            for dy in (-1,0,1):
                for dx in (-1,0,1):
                    if v>=0 or dx==dy==0:
                        z[(h-1-7-dy)*w+7*j+8-i+dx] = abs(v)
        (folder/"depth.pfm").write_bytes(f"Pf\n{w} {h}\n-1.0\n".encode()+struct.pack(f"<{w*h}f",*z))
    write_project(root,dict(schema=2,mode="object",views=views))
    (root/"cameras.json").write_text(json.dumps(dict(schema=1,cameras=cameras)))
    count = len(vertices)+len(untested)
    (dense/"dense.json").write_text(json.dumps(dict(schema=1,points=count,maps=5)))
    header = (f"ply\nformat ascii 1.0\nelement vertex {count}\n"
              "property double x\nproperty double y\nproperty double z\n"
              "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n")
    original = (header+"\n".join(vertices+untested)+"\n").encode()
    (dense/"dense.ply").write_bytes(original)
    out = root/"filtered"
    run(out)
    run(out, False)
    assert (dense/"dense.ply").read_bytes() == original
    rows = (out/"dense.ply").read_text().splitlines()
    expected = [v for v,(_,keep) in zip(vertices,cases) if keep]+untested
    assert rows[10:] == expected and int(rows[2].split()[-1])==len(expected)
    summary = json.loads((out/"visibility.json").read_bytes())
    assert summary["kept"]==len(expected) and summary["input"]==count
    assert summary["unobserved"]==6
    assert summary["verified_poses"]==4
    (folder/"depth.json").write_text(json.dumps(dict(info,t=[0,0,1])))
    run(root/"pose",False)
    (folder/"depth.json").write_text(json.dumps(dict(info,fx=50)))
    run(root/"mismatch",False)
    (folder/"depth.json").unlink()
    run(root/"missing",False)
