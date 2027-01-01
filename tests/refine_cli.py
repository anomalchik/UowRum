"""Photo refinement approaches a known relief; watertight surfaces close gaps on demand."""
import json
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image
from uow_file import write_project

W, H, F = 320, 240, 400.
rng = np.random.default_rng(5)


def relief(x, y):
    return 4-.03*np.exp(-((x-.35)**2+(y-.1)**2)/.02)-.015*np.sin(9*x)*np.cos(8*y)


def paint(x, y):
    """Smooth random pattern with details of several sizes."""
    value = np.zeros_like(x)
    for a, b, c, d in waves:
        value += d*np.sin(a*x+b*y+c)
    return np.clip(128+38*value, 5, 250)


waves = [(*(rng.normal(size=2)*s), rng.uniform(0, 6.3), 1/np.sqrt(8)) for s in (12, 25, 45, 70) for _ in range(8)]


def scene(root):
    v, u = np.indices((H, W))
    views, cams, points = [], [], []
    for i, (tx, ty) in enumerate([(-.9, 0), (-.45, .4), (0, 0), (.45, -.4), (.9, 0), (0, .8), (0, -.8)]):
        a, b = (u-(W-1)/2)/F, (v-(H-1)/2)/F
        z = np.full(a.shape, 4.)
        for _ in range(60):
            z = relief(a*z-tx, b*z-ty)
        x, y = a*z-tx, b*z-ty
        name = f"{i}.png"
        gray = paint(x, y).astype(np.uint8)
        Image.fromarray(np.stack([gray]*3, -1)).save(root/name)
        views.append(dict(photo=name, width=W, height=H, metadata=dict(orientation=1)))
        cam = dict(frame=i+1, registered=True, file=name, width=W, height=H, fx=F, fy=F, cx=(W-1)/2, cy=(H-1)/2,
                   R=[1, 0, 0, 0, 1, 0, 0, 0, 1], t=[tx, ty, 0])
        cams.append(cam)
        # Depth maps share a bias; averaging them cannot remove it.
        depth = (z+.02*np.sin(23*x+1)*np.sin(19*y)+.004*rng.normal(size=z.shape)).astype(np.float32)
        depth[(x+.5)**2+(y+.2)**2 < .17**2] = 0
        folder = root/f"frame-{i+1}"
        folder.mkdir()
        (folder/"depth.json").write_text(json.dumps(dict(schema=1, reference=i+1, **cam)))
        (folder/"depth.pfm").write_bytes(f"Pf\n{W} {H}\n-1.0\n".encode()+depth[::-1].tobytes())
        ok = depth > 0
        points.append(np.stack([a*depth-tx, b*depth-ty, depth], -1)[ok])
    p = np.concatenate(points)
    write_project(root,dict(schema=2, mode="object", views=views))
    (root/"cameras.json").write_text(json.dumps(dict(schema=1, cameras=cams)))
    (root/"dense.json").write_text(json.dumps(dict(schema=1, maps=7, points=len(p), detail=False, use_masks=False)))
    rows = "".join("%.6f %.6f %.6f 90 90 90\n" % tuple(q) for q in p)
    (root/"dense.ply").write_text(f"ply\nformat ascii 1.0\nelement vertex {len(p)}\n"
        "property double x\nproperty double y\nproperty double z\n"
        "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n"+rows, newline="\n")


def mesh(name, *options, ok=True):
    r = subprocess.run([sys.argv[1], "mesh", root, root, root, root/name, *options], capture_output=True)
    assert (r.returncode == 0) == ok, r.stderr
    if not ok:
        return
    report = json.loads((root/name/"mesh.json").read_text())
    data = (root/name/"mesh.ply").read_bytes()
    data = data[data.index(b"end_header\n")+11:]
    v = np.frombuffer(data, np.dtype([("p", "<f4", 3), ("c", "u1", 3)]), report["vertices"])["p"]
    f = np.frombuffer(data, np.dtype([("n", "u1"), ("i", "<u4", 3)]), report["faces"], 15*report["vertices"])["i"]
    centre = v[f].mean(1)
    inner = (abs(centre[:, 0]) < 1) & (abs(centre[:, 1]) < .7)
    hole = (centre[:, 0]+.5)**2+(centre[:, 1]+.2)**2 < .06**2
    keep = inner & ((centre[:, 0]+.5)**2+(centre[:, 1]+.2)**2 > .22**2)
    q = centre[keep]
    error = np.sqrt(np.mean((q[:, 2]-relief(q[:, 0], q[:, 1]))**2))
    e = np.cross(v[f[:, 1]]-v[f[:, 0]], v[f[:, 2]]-v[f[:, 0]])
    assert (e[keep][:, 2] < 0).mean() > .99, "faces should point toward the cameras"
    return error, hole.sum(), len(f), report


with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    scene(root)
    plain = mesh("plain", "--adaptive", "--denoise")
    refined = mesh("refined", "--adaptive", "--denoise", "--refine", "1")
    print("adaptive", plain[:3], refined[:3])
    assert refined[0] < .4*plain[0] and refined[3]["refine"] == 1
    whole = mesh("whole", "--poisson", "--denoise")
    fine = mesh("fine", "--poisson", "--denoise", "--refine", "2")
    print("watertight", whole[:3], fine[:3])
    assert fine[0] < .45*whole[0] and fine[2] > 3*whole[2]
    small = mesh("small", "--poisson", "--refine", "1", "--holes", "all", "--max-faces", "9000")
    opened = mesh("open", "--poisson", "--holes", "none")
    print("limited", small[:3], "open", opened[:3])
    # Reducing 23000 faces to 9000 costs accuracy but must not undo the refinement.
    assert small[2] <= 9100 and small[0] < .9*whole[0]
    assert small[1] > 0 and opened[1] == 0
    mesh("bad", "--poisson", "--adaptive", ok=False)
    mesh("bad", "--refine", "3", ok=False)
    mesh("bad", "--poisson", "--holes", "some", ok=False)
