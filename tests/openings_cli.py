"""Black openings are cut out of the mesh; shadows, dark paint and black plastic stay."""
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image
from uow_file import write_project

W, H, F, Z = 480, 360, 600., 4.
HOLE, SHADOW, PAINT, TRIM = (-.7, 0), (.35, .1), (-.1, -.55), (-.35, .45)


def tone(x, y):
    value = 150+12*np.sin(31*x)*np.sin(27*y)
    value *= 1-.97*np.exp(-((x-SHADOW[0])**2+(y-SHADOW[1])**2)/(2*.4**2))
    value = np.where(np.maximum(abs(x-PAINT[0]), abs(y-PAINT[1])) < .13, 42, value)
    # Black plastic of a lamp: mostly dark gray with black spots, inside a dim frame.
    trim = np.maximum(abs(x-TRIM[0]), abs(y-TRIM[1]))
    value = np.where(trim < .25, 75, value)
    value = np.where(trim < .11, 14+9*np.sin(40*x)*np.sin(40*y), value)
    return np.where(np.hypot(x-HOLE[0], y-HOLE[1]) < .11, 2, value)


with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    v, u = np.indices((H, W))
    views, cams, points = [], [], []
    for i, (tx, ty) in enumerate([(-.4, 0), (0, 0), (.4, 0), (0, .3), (0, -.3)]):
        # The depth maps cover the opening with the surface around it.
        x, y = (u-(W-1)/2)/F*Z-tx, (v-(H-1)/2)/F*Z-ty
        Image.fromarray(np.stack([tone(x, y).astype(np.uint8)]*3, -1)).save(root/f"{i}.png")
        views.append(dict(photo=f"{i}.png", width=W, height=H, metadata=dict(orientation=1)))
        cam = dict(frame=i+1, registered=True, file=f"{i}.png", width=W, height=H, fx=F, fy=F, cx=(W-1)/2, cy=(H-1)/2,
                   R=[1, 0, 0, 0, 1, 0, 0, 0, 1], t=[tx, ty, 0])
        cams.append(cam)
        folder = root/f"frame-{i+1}"
        folder.mkdir()
        (folder/"depth.json").write_text(json.dumps(dict(schema=1, reference=i+1, **cam)))
        (folder/"depth.pfm").write_bytes(f"Pf\n{W} {H}\n-1.0\n".encode()+np.full((H, W), Z, np.float32).tobytes())
        (folder/"normals.raw").write_bytes(np.tile(np.array([0, 0, -127], np.int8), W*H).tobytes())
        points.append(np.stack([x, y, np.full_like(x, Z)], -1).reshape(-1, 3))
    p = np.concatenate(points)
    write_project(root,dict(schema=2, mode="object", views=views))
    (root/"cameras.json").write_text(json.dumps(dict(schema=1, cameras=cams)))
    (root/"dense.json").write_text(json.dumps(dict(schema=1, maps=5, points=len(p), detail=False, use_masks=False)))
    (root/"dense.ply").write_text(f"ply\nformat ascii 1.0\nelement vertex {len(p)}\n"
        "property double x\nproperty double y\nproperty double z\n"
        "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n"
        + "".join("%.6f %.6f %.6f 90 90 90\n" % tuple(q) for q in p), newline="\n")

    def covered(holes):
        out = root/holes
        r = subprocess.run([sys.argv[1], "mesh", root, root, root, out, "--poisson", "--voxel", ".014", "--holes", holes],
                           capture_output=True)
        assert r.returncode == 0, r.stderr
        report = json.loads((out/"mesh.json").read_text())
        data = (out/"mesh.ply").read_bytes()
        data = data[data.index(b"end_header\n")+11:]
        n = report["vertices"]
        q = np.frombuffer(data, np.dtype([("p", "<f4", 3), ("c", "u1", 3)]), n)["p"]
        f = np.frombuffer(data, np.dtype([("n", "u1"), ("i", "<i4", 3)]), report["faces"], 15*n)["i"]
        middle = q[f].mean(1)
        area = np.linalg.norm(np.cross(q[f[:, 1]]-q[f[:, 0]], q[f[:, 2]]-q[f[:, 0]]), axis=1)/2
        return [area[np.hypot(*(middle[:, :2]-c).T) < .08].sum()/(np.pi*.08**2) for c in (HOLE, SHADOW, PAINT, TRIM)]

    result, closed = covered("small"), covered("all")
    print("covered: hole, shadow, paint, trim", np.round(result, 2), "all closed", np.round(closed, 2))
    assert result[0] < .1 and min(result[1:]) > .9
    assert min(closed) > .9
