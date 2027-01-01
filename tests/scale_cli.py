"""The mesh is fine where photos are close and coarse in the distance; stray points do not matter."""
import json
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image
from uow_file import write_project


def main(root):
    w = 256
    views, cams = [], []
    z = np.where(np.arange(w) < w//2, 4, 24)[None].repeat(w, 0).astype("<f4")
    v, u = np.mgrid[:w, :w]
    z *= (1+.004*np.sin(u*.5)*np.sin(v*.5)).astype("<f4")  # the same relief in photo pixels on both walls
    for i in range(3):
        name = f"{i}.png"
        Image.new("RGB", (w, w), (90, 120, 60)).save(root/name)
        views.append(dict(photo=name, width=w, height=w, metadata=dict(orientation=1)))
        cam = dict(frame=i+1, registered=True, file=name, width=w, height=w, fx=200, fy=200, cx=127.5, cy=127.5,
                   R=[1, 0, 0, 0, 1, 0, 0, 0, 1], t=[.002*i, 0, 0])
        cams.append(cam)
        d = root/f"frame-{i+1}"
        d.mkdir()
        (d/"depth.json").write_text(json.dumps(dict(schema=1, reference=i+1, **cam)))
        (d/"depth.pfm").write_bytes(b"Pf\n%d %d\n-1.0\n" % (w, w)+z[::-1].tobytes())
    points = np.stack([(u-127.5)*z/200, (v-127.5)*z/200, z], -1).reshape(-1, 3)
    points = np.concatenate([points, [[1e6, 2e5, 4e6]]])
    text = "ply\nformat ascii 1.0\nelement vertex %d\n" % len(points)
    text += "".join(f"property double {k}\n" for k in "xyz")
    text += "".join(f"property uchar {k}\n" for k in ("red", "green", "blue"))+"end_header\n"
    text += "".join("%.6f %.6f %.6f 90 120 60\n" % tuple(p) for p in points)
    (root/"dense.ply").write_text(text, newline="\n")
    (root/"dense.json").write_text(json.dumps(dict(schema=1, maps=3, points=len(points), detail=False, use_masks=False)))
    write_project(root,dict(schema=2, mode="object", views=views))
    (root/"cameras.json").write_text(json.dumps(dict(schema=1, cameras=cams)))
    def mesh(name, *extra):
        p = subprocess.run([sys.argv[1], "mesh", root, root, root, root/name, "--poisson", *extra], capture_output=True)
        assert p.returncode == 0, p.stderr
        report = json.loads((root/name/"mesh.json").read_text())
        data = (root/name/"mesh.ply").read_bytes()
        end = data.index(b"end_header\n")+11
        count = report["vertices"]
        vertices = np.frombuffer(data, np.dtype([("p", "<f4", 3), ("c", "u1", 3)]), count, end)["p"]
        faces = np.frombuffer(data, np.dtype([("n", "u1"), ("i", "<u4", 3)]), report["faces"], end+15*count)["i"]
        assert np.abs(vertices).max() < 40, np.abs(vertices).max()
        corners = vertices[faces]
        depth = corners[..., 2].mean(1)
        edge = np.linalg.norm(corners[:, 0]-corners[:, 1], axis=1)
        return edge[abs(depth-4) < .2], edge[abs(depth-24) < 1]
    near, far = mesh("mesh")
    assert len(near) > 2000 and len(far) > 2000, (len(near), len(far))
    ratio = np.median(far)/np.median(near)
    assert 3 < ratio < 12, ratio
    # Simplification must not spend the budget on the distant wall.
    a, b = mesh("small", "--max-faces", str((len(near)+len(far))//4))
    kept = len(a)/len(near)/(len(b)/len(far))
    assert kept > .7, (kept, len(near), len(far), len(a), len(b))
    print("kept near / far", kept)
    print("near, far edges", np.median(near), np.median(far))


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        main(Path(tmp))
