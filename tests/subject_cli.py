"""The mesh keeps the subject the photographs are aimed at; without a common aim everything stays."""
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image
from uow_file import write_project

W, H, F = 320, 240, 300.
NEAR, FAR = 4., 12.


def scene(root, aimed, close=0):
    """A square board in front of a remote wall, seen by five cameras."""
    root.mkdir()
    v, u = np.indices((H, W))
    views, cams, points = [], [], []
    for i, (a, far) in enumerate([(a, NEAR) for a in (-.5, -.25, 0, .25, .5)]+[(a, 1.5) for a in np.linspace(-.4, .4, close)]):
        # Aimed: a walk around the board. Otherwise: a straight walk along it.
        c, s = (np.cos(a), np.sin(a)) if aimed else (1., 0.)
        R = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
        centre = np.array([0, 0, NEAR])-R[2]*far if aimed else np.array([a, 0, 0])
        rays = np.stack([(u-(W-1)/2)/F, (v-(H-1)/2)/F, np.ones((H, W))], -1) @ R
        near, far = (NEAR-centre[2])/rays[..., 2], (FAR-centre[2])/rays[..., 2]
        hit = centre+rays*near[..., None]
        board = np.maximum(abs(hit[..., 0]), abs(hit[..., 1])) < 1
        z = np.where(board, near, far)
        p = centre+rays*z[..., None]
        tone = 130+40*np.sin(9*p[..., 0])*np.sin(9*p[..., 1])
        Image.fromarray(np.stack([tone.astype(np.uint8)]*3, -1)).save(root/f"{i}.png")
        views.append(dict(photo=f"{i}.png", width=W, height=H, metadata=dict(orientation=1)))
        cam = dict(frame=i+1, registered=True, file=f"{i}.png", width=W, height=H, fx=F, fy=F, cx=(W-1)/2, cy=(H-1)/2,
                   R=R.ravel().tolist(), t=(-R@centre).tolist())
        cams.append(cam)
        folder = root/f"frame-{i+1}"
        folder.mkdir()
        (folder/"depth.json").write_text(json.dumps(dict(schema=1, reference=i+1, **cam)))
        (folder/"depth.pfm").write_bytes(f"Pf\n{W} {H}\n-1.0\n".encode()+z[::-1].astype("<f4").tobytes())
        (folder/"normals.raw").write_bytes(np.tile(np.array([0, 0, -127], np.int8), W*H).tobytes())
        points.append(p.reshape(-1, 3))
    p = np.concatenate(points)
    write_project(root,dict(schema=2, mode="object", views=views))
    (root/"cameras.json").write_text(json.dumps(dict(schema=1, cameras=cams)))
    (root/"dense.json").write_text(json.dumps(dict(schema=1, maps=len(cams), points=len(p), detail=False, use_masks=False)))
    (root/"dense.ply").write_text(f"ply\nformat ascii 1.0\nelement vertex {len(p)}\n"
        "property double x\nproperty double y\nproperty double z\n"
        "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n"
        + "".join("%.6f %.6f %.6f 90 90 90\n" % tuple(q) for q in p), newline="\n")


def mesh(root, name, *flags):
    out = root/name
    r = subprocess.run([sys.argv[1], "mesh", root, root, root, out, "--poisson", *flags], capture_output=True)
    assert r.returncode == 0, r.stderr
    report = json.loads((out/"mesh.json").read_text())
    data = (out/"mesh.ply").read_bytes()
    data = data[data.index(b"end_header\n")+11:]
    return report, np.frombuffer(data, np.dtype([("p", "<f4", 3), ("c", "u1", 3)]), report["vertices"])["p"]


with tempfile.TemporaryDirectory() as tmp:
    around, along, closer = Path(tmp)/"around", Path(tmp)/"along", Path(tmp)/"closer"
    scene(around, True)
    scene(along, False)
    scene(closer, True, 5)
    _, p = mesh(around, "all")
    assert p[:, 2].max() > FAR-.5
    report, p = mesh(around, "cut", "--subject")
    print("subject", p.min(0).round(2), p.max(0).round(2), "excluded", report["excluded"])
    assert report["subject"] and report["excluded"] > 0
    assert p[:, 2].max() < NEAR+.5
    assert min(-p[:, :2].min(0).max(), p[:, :2].max(0).min()) > .93
    report, p = mesh(along, "cut", "--subject")
    assert not report["subject"] and report["excluded"] == 0 and p[:, 2].max() > FAR-.5
    report, p = mesh(closer, "cut", "--subject")
    print("with close-ups", p.min(0).round(2), p.max(0).round(2))
    assert report["subject"] and p[:, 2].max() < NEAR+.5
    assert min(-p[:, :2].min(0).max(), p[:, :2].max(0).min()) > .93
