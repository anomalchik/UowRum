"""Render an exported model from real camera poses next to the photos.

compare_photo.py PROJECT ALIGN_DIR TEXTURE_OR_MESH_DIR OUT.png [--frames 1,20,40] [--side 1600] [--crop]
Prints per frame: coverage, PSNR and SSIM inside the model, and the detail ratio
(model / photo high-frequency energy; below 1 is blur, above 1 is noise).
"""
import argparse
import json
from pathlib import Path
import struct
import numpy as np
import cv2


def read_glb(path):
    data = path.read_bytes()
    size = struct.unpack_from("<I", data, 12)[0]
    doc = json.loads(data[20:20+size])
    binary = data[28+size:]
    views = [binary[v.get("byteOffset", 0):v.get("byteOffset", 0)+v["byteLength"]] for v in doc["bufferViews"]]
    vertices = np.frombuffer(views[0], "<f4").reshape(-1, 8)
    faces = np.frombuffer(views[1], "<u4").reshape(-1, 3)
    texture = cv2.imdecode(np.frombuffer(views[2], np.uint8), cv2.IMREAD_COLOR)
    position = vertices[:, :3]*np.array([1, -1, -1], np.float32)
    return position, vertices[:, 3:6]*np.array([1, -1, -1], np.float32), vertices[:, 6:], faces, texture


def read_ply(path):
    """A mesh before texturing: vertex colours instead of a texture."""
    data = path.read_bytes()
    end = data.index(b"end_header\n")+11
    counts = [int(line.split()[2]) for line in data[:end].decode().splitlines() if line.startswith("element")]
    v = np.frombuffer(data, np.dtype([("p", "<f4", 3), ("c", "u1", 3)]), counts[0], end)
    f = np.frombuffer(data, np.dtype([("n", "u1"), ("i", "<u4", 3)]), counts[1], end+15*counts[0])["i"]
    position = v["p"].astype(np.float64)
    normal = np.zeros_like(position)
    cross = np.cross(position[f[:, 1]]-position[f[:, 0]], position[f[:, 2]]-position[f[:, 0]])
    for i in range(3):
        for axis in range(3):
            normal[:, axis] += np.bincount(f[:, i], cross[:, axis], len(position))
    normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-20)
    return position, normal, v["c"][:, ::-1].astype(np.float32), f, None


def render(model, cam, side):
    position, normal, uv, faces, texture = model
    scale = min(1, side/max(cam["width"], cam["height"]))
    w, h = round(cam["width"]*scale), round(cam["height"]*scale)
    r = np.array(cam["R"]).reshape(3, 3)
    q = position@r.T+np.array(cam["t"])
    z = np.where(q[:, 2] > 1e-6, q[:, 2], np.nan)
    p = np.stack([(q[:, 0]/z*cam["fx"]+cam["cx"]+.5)*scale-.5, (q[:, 1]/z*cam["fy"]+cam["cy"]+.5)*scale-.5], 1)
    corner = p[faces]
    lo, hi = corner.min(1), corner.max(1)
    ok = np.isfinite(corner).all((1, 2)) & (hi[:, 0] >= 0) & (hi[:, 1] >= 0) & (lo[:, 0] < w) & (lo[:, 1] < h)
    extent = np.ceil((hi-lo).max(1)*1.5).clip(1, 400)
    depth = np.full(w*h, np.inf)
    color = np.zeros((w*h, 3), np.float32)
    shade = np.zeros((w*h, 3), np.float32)
    # Sample every triangle at no less than 1.5 points per pixel, then keep the nearest sample.
    for n in np.unique(extent[ok]).astype(int):
        ids = np.nonzero(ok & (extent == n))[0]
        a, b = np.meshgrid(np.arange(n+1), np.arange(n+1))
        keep = a+b <= n
        bary = np.stack([n-a[keep]-b[keep], a[keep], b[keep]], 1)/n
        # Pull samples inside so that UV lookups do not cross chart borders.
        bary = bary*.98+.02/3
        step = max(1, 4000000//len(bary))
        for s in range(0, len(ids), step):
            f = faces[ids[s:s+step]]
            xy = np.einsum("kc,fcd->fkd", bary, p[f]).reshape(-1, 2)
            zz = np.einsum("kc,fc->fk", bary, z[f]).reshape(-1)
            x, y = np.rint(xy[:, 0]), np.rint(xy[:, 1])
            inside = (x >= 0) & (y >= 0) & (x < w) & (y < h)
            pixel = (y[inside]*w+x[inside]).astype(int)
            zz = zz[inside]
            order = np.argsort(zz, kind="stable")
            unique, first = np.unique(pixel[order], return_index=True)
            pick = order[first]
            near = zz[pick] < depth[unique]
            unique, pick = unique[near], pick[near]
            depth[unique] = zz[pick]
            source = np.nonzero(inside)[0][pick]
            tri, sample = source//len(bary), source % len(bary)
            t = np.einsum("nc,ncd->nd", bary[sample], uv[f[tri]])
            shade[unique] = np.einsum("nc,ncd->nd", bary[sample], normal[f[tri]])@r.T
            if texture is None:
                color[unique] = t
                continue
            size = texture.shape[0]
            m = (t*size-.5).astype(np.float32)
            for c in range(0, len(m), 30000):
                part = m[c:c+30000]
                color[unique[c:c+30000]] = cv2.remap(texture, part[None, :, 0], part[None, :, 1], cv2.INTER_LINEAR,
                                                     borderMode=cv2.BORDER_REPLICATE)[0]
    mask = np.isfinite(depth).reshape(h, w)
    light = np.clip(-shade[:, 2]*.8-shade[:, 0]*.3-shade[:, 1]*.4, 0, 1)*225+15
    relief = np.where(mask.reshape(-1), light, 58).reshape(h, w).astype(np.uint8)
    return color.reshape(h, w, 3), mask, relief


def measure(photo, model, mask):
    inner = cv2.erode(mask.astype(np.uint8), np.ones((9, 9))) > 0
    if inner.sum() < 1000:
        return None
    a, b = (cv2.cvtColor(np.clip(i, 0, 255).astype(np.uint8), cv2.COLOR_BGR2GRAY).astype(np.float32) for i in (photo, model))
    # Exposure of a single photo is not an error of the model.
    b = b*np.median(a[inner])/max(1, np.median(b[inner]))
    g = lambda i, s=1.5: cv2.GaussianBlur(i, (0, 0), s)
    ma, mb = g(a), g(b)
    va, vb, cov = g(a*a)-ma*ma, g(b*b)-mb*mb, g(a*b)-ma*mb
    ssim = ((2*ma*mb+6.5)*(2*cov+58.5))/((ma*ma+mb*mb+6.5)*(va+vb+58.5))
    psnr = 10*np.log10(255**2/np.mean((a[inner]-b[inner])**2))
    detail = np.sqrt(np.mean((b-g(b, 2))[inner]**2)/np.mean((a-g(a, 2))[inner]**2))
    return psnr, ssim[inner].mean(), detail


def undistort(image, cam):
    if "k1" not in cam:
        return image
    k = np.array([[cam["fx"], 0, cam["cx"]], [0, cam["fy"], cam["cy"]], [0, 0, 1.]])
    return cv2.undistort(image, k, np.array([cam["k1"], cam["k2"], 0, 0]))


def main():
    parser = argparse.ArgumentParser()
    for name in ("project", "align", "texture", "out"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--frames", default="")
    parser.add_argument("--side", type=int, default=1600)
    parser.add_argument("--crop", action="store_true", help="show the model area only")
    o = parser.parse_args()
    views = json.loads((o.project/"project.json").read_text(encoding="utf-8"))["views"]
    cams = json.loads((o.align/"cameras.json").read_text(encoding="utf-8"))["cameras"]
    active = [i for i, c in enumerate(cams) if c["registered"]]
    chosen = [int(i)-1 for i in o.frames.split(",")] if o.frames else active[::max(1, len(active)//6)][:6]
    model = read_glb(o.texture/"model.glb") if (o.texture/"model.glb").exists() else read_ply(o.texture/"mesh.ply")
    rows, scores = [], []
    for i in chosen:
        if not cams[i]["registered"]:
            continue
        color, mask, relief = render(model, cams[i], o.side)
        file = o.project/views[i]["photo"]
        photo = cv2.imdecode(np.fromfile(file, np.uint8), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
        photo = undistort(photo, cams[i])
        photo = cv2.resize(photo, mask.shape[::-1], interpolation=cv2.INTER_AREA).astype(np.float32)
        area = mask
        if views[i].get("mask"):
            m = undistort(cv2.imdecode(np.fromfile(o.project/views[i]["mask"], np.uint8), cv2.IMREAD_GRAYSCALE), cams[i])
            area = mask & (cv2.resize(m, mask.shape[::-1], interpolation=cv2.INTER_NEAREST) > 127)
        s = measure(photo, color, area)
        if s:
            scores.append(s)
            print(f"frame {i+1:3}  model {mask.mean():.2f}  PSNR {s[0]:.2f}  SSIM {s[1]:.3f}  detail {s[2]:.2f}", flush=True)
        shown = np.where(mask[..., None], color, 58)
        tiles = [photo, shown, cv2.cvtColor(relief, cv2.COLOR_GRAY2BGR).astype(np.float32)]
        if o.crop and mask.any():
            y, x = np.nonzero(mask)
            box = np.s_[y.min():y.max()+1, x.min():x.max()+1]
            tiles = [t[box] for t in tiles]
        height = 620
        rows.append(np.hstack([cv2.resize(t, (660, height), interpolation=cv2.INTER_AREA) if not o.crop else
            cv2.copyMakeBorder(t2 := cv2.resize(t, None, fx=(f := min(660/t.shape[1], height/t.shape[0])), fy=f, interpolation=cv2.INTER_AREA),
                               0, height-t2.shape[0], 0, 660-t2.shape[1], cv2.BORDER_CONSTANT) for t in tiles]))
    if scores:
        print("mean       PSNR %.2f  SSIM %.3f  detail %.2f" % tuple(np.mean(scores, axis=0)))
    ok, png = cv2.imencode(".png", np.vstack(rows).astype(np.uint8))
    png.tofile(o.out)


if __name__ == "__main__":
    main()
