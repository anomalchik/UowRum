"""Verify registered PINHOLE cameras, tracks and points via COLMAP text and binary."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import pycolmap

def check(source,output):
    data=json.loads((source/"cameras.json").read_bytes())
    cameras={c["frame"]:c for c in data["cameras"] if c["registered"]}
    if len({c["file"] for c in cameras.values()})!=len(cameras):
        raise ValueError("Duplicate image names")
    points=np.loadtxt(source/"sparse.ply",skiprows=10,ndmin=2)
    tracks=[[] for _ in points]
    observations={i:[] for i in cameras}
    with (source/"tracks.csv").open() as stream:
        for row in csv.DictReader(stream):
            frame,idx=int(row["frame"]),int(row["point"])
            # COLMAP measures from the top left corner, not the first pixel centre.
            uv=np.array([float(row["x"]),float(row["y"])])+.5
            tracks[idx].append((frame,len(observations[frame])))
            observations[frame].append((uv,idx+1))
    output.mkdir()
    with (output/"cameras.txt").open("w") as intr,(output/"images.txt").open("w",encoding="utf8") as images:
        for i,c in cameras.items():
            print(i,"PINHOLE",c["width"],c["height"],c["fx"],c["fy"],c["cx"]+.5,c["cy"]+.5,file=intr)
            q=Rotation.from_matrix(np.reshape(c["R"],(3,3))).as_quat()
            print(i,*q[[3,0,1,2]],*c["t"],i,c["file"],file=images)
            print(" ".join(f"{u} {v} {k}" for (u,v),k in observations[i]),file=images)
    with (output/"points3D.txt").open("w") as stream:
        for i,p in enumerate(points):
            print(i+1,*p[:3],*map(int,p[3:]),0,*[v for pair in tracks[i] for v in pair],file=stream)
    reconstruction=pycolmap.Reconstruction()
    reconstruction.read_text(str(output))
    binary=output/"binary"
    binary.mkdir()
    reconstruction.write_binary(str(binary))
    loaded=pycolmap.Reconstruction(str(binary))
    assert loaded.num_reg_images()==len(cameras) and loaded.num_points3D()==len(points)
    errors=[]
    for i,c in cameras.items():
        image=loaded.images[i]
        pose=image.cam_from_world()
        np.testing.assert_allclose(pose.rotation.matrix().flatten(),c["R"],atol=1e-9)
        np.testing.assert_allclose(pose.translation,c["t"],atol=1e-9)
        camera=loaded.cameras[image.camera_id]
        np.testing.assert_allclose(camera.params,[c["fx"],c["fy"],c["cx"]+.5,c["cy"]+.5])
        assert image.name==c["file"] and len(image.points2D)==len(observations[i])
        uv=np.array([p.xy for p in image.points2D])
        np.testing.assert_allclose(uv,[p for p,_ in observations[i]])
        ids=[p.point3D_id for p in image.points2D]
        assert ids==[k for _,k in observations[i]]
        xyz=points[np.array(ids)-1,:3]@pose.rotation.matrix().T+pose.translation
        errors.extend(np.linalg.norm(camera.img_from_cam(xyz)-uv,axis=1))
    for i,p in loaded.points3D.items():
        assert {(e.image_id,e.point2D_idx) for e in p.track.elements}==set(tracks[i-1])
    np.testing.assert_allclose([loaded.points3D[i+1].xyz for i in range(len(points))],points[:,:3])
    print(json.dumps(dict(version=pycolmap.__version__,cameras=len(cameras),points=len(points),
                          observations=len(errors),median_px=np.median(errors))))

if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("source",type=Path)
    parser.add_argument("output",type=Path)
    args=parser.parse_args()
    check(args.source,args.output)
