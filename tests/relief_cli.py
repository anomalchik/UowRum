"""Photo refinement keeps narrow slats and evens out a panel without texture."""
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
    # Slats on the left, a bent panel without any pattern on the right.
    return 4+.06*x*x-.03/(1+np.exp(-40*np.sin(2*np.pi*y/.2)))*(x < -.15)


def paint(x, y):
    """Smooth random pattern with details of several sizes."""
    value = np.zeros_like(x)
    for a, b, c, d in waves:
        value += d*np.sin(a*x+b*y+c)
    return np.clip(128+38*value/(1+np.exp((x-.1)/.02)), 5, 250)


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
        depth = (z+.006*np.sin(61*x+1)*np.sin(53*y)+.004*rng.normal(size=z.shape)).astype(np.float32)
        folder = root/f"frame-{i+1}"
        folder.mkdir()
        (folder/"depth.json").write_text(json.dumps(dict(schema=1, reference=i+1, **cam)))
        (folder/"depth.pfm").write_bytes(f"Pf\n{W} {H}\n-1.0\n".encode()+depth[::-1].tobytes())
        ok = depth > 0
        h = 1e-4
        n = np.stack([(relief(x+h, y)-relief(x-h, y))/(2*h), (relief(x, y+h)-relief(x, y-h))/(2*h), -np.ones_like(x)], -1)
        n[..., :2] += .15*rng.normal(size=(*x.shape, 2))
        n /= np.linalg.norm(n, axis=-1, keepdims=True)
        (folder/"normals.raw").write_bytes(np.round(n*127).astype(np.int8).tobytes())
        points.append(np.stack([a*depth-tx, b*depth-ty, depth], -1)[ok])
    p = np.concatenate(points)
    write_project(root,dict(schema=2, mode="object", views=views))
    (root/"cameras.json").write_text(json.dumps(dict(schema=1, cameras=cams)))
    (root/"dense.json").write_text(json.dumps(dict(schema=1, maps=7, points=len(p), detail=False, use_masks=False)))
    rows = "".join("%.6f %.6f %.6f 90 90 90\n" % tuple(q) for q in p)
    (root/"dense.ply").write_text(f"ply\nformat ascii 1.0\nelement vertex {len(p)}\n"
        "property double x\nproperty double y\nproperty double z\n"
        "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n"+rows, newline="\n")


def mesh(name, *options):
    r = subprocess.run([sys.argv[1], "mesh", root, root, root, root/name, "--poisson", "--voxel", ".014", *options],
                       capture_output=True)
    assert r.returncode == 0, r.stderr
    report = json.loads((root/name/"mesh.json").read_text())
    data = (root/name/"mesh.ply").read_bytes()
    data = data[data.index(b"end_header\n")+11:]
    v = np.frombuffer(data, np.dtype([("p", "<f4", 3), ("c", "u1", 3)]), report["vertices"])["p"]
    x, y, z = v.T
    inner = abs(y) < .6
    error = (z-relief(x, y))[inner & (x > .25) & (x < .9)]
    slats = inner & (x > -.9) & (x < -.25)
    s, flat = np.sin(2*np.pi*y/.2), z-.06*x*x
    return error.std(), np.median(flat[slats & (s < -.7)])-np.median(flat[slats & (s > .7)])


with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    scene(root)
    bare = mesh("bare")
    refined = mesh("refined", "--refine", "1")
    print("panel noise, slat height", bare, refined)
    assert bare[1] > .027 and refined[1] > .027
    assert refined[0] < .5*bare[0]
