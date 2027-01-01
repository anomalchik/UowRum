"""Masked, uneven full turn on a fixed background, from JPEG to GLB."""
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image
from texture_cli import validate
from uow_file import read_project


def create(folder):
    folder.mkdir()
    rng=np.random.default_rng(1701)
    w,h=480,320
    f=480
    y,x=np.indices((h,w))
    u=(x-(w-1)/2)/f
    v=(y-(h-1)/2)/f
    # A vertical cylinder of radius 1, axis at Z=4.2.
    det=1-(4.2**2-1)*u*u
    z=(4.2-np.sqrt(np.maximum(0,det)))/(1+u*u)
    mask=(det>0)&(abs(v*z)<.94)
    s=np.arctan2(u*z,4.2-z)
    bg=rng.integers(0,256,(h,w,3),dtype=np.uint8)
    pattern=rng.integers(0,256,(96,320,3),dtype=np.uint8)
    tex=np.asarray(Image.fromarray(pattern).resize((1280,384),Image.Resampling.BICUBIC))
    exif=Image.Exif()
    exif[34665]={41989:36}
    for i in range(24):
        angle=np.deg2rad(15*i+2*np.sin(i*1.7))
        a=((s+angle)*1280/(2*np.pi)).astype(int)%1280
        b=np.clip((v*z*200+192).astype(int),0,383)
        rgb=np.where(mask[:,:,None],tex[b,a],bg)
        Image.fromarray(rgb).save(folder/f"{i:02}.jpg",quality=98,subsampling=0,exif=exif)
        Image.fromarray(mask.astype("uint8")*255).save(folder/f"{i:02}_msk.png")


def geometry(folder,poses):
    # Recover centre and scale from the camera trajectory, never from the
    # reconstructed surface. Compare against the finite open lateral wall.
    cameras=[(np.array(c["R"]).reshape(3,3),np.array(c["t"])) for c in poses if c["registered"]]
    centres=np.array([-r.T@t for r,t in cameras])
    axes=np.array([r[2] for r,t in cameras])
    centred=axes-axes.mean(0)
    distance=-np.sum(centred*(centres-centres.mean(0)))/np.sum(centred**2)
    assert distance>0
    centre=np.mean(centres+distance*axes,axis=0)
    report=json.loads((folder/"mesh.json").read_bytes())
    with (folder/"mesh.ply").open("rb") as f:
        for _ in range(12):
            f.readline()
        p=np.fromfile(f,dtype=[("p","<f4",3),("c","u1",3)],count=report["vertices"])["p"]
        faces=np.fromfile(f,dtype=[("n","u1"),("f","<i4",3)])["f"]
    x,y,z=((p-centre)@cameras[0][0].T*(4.2/distance)).T
    error=np.hypot(np.hypot(x,z)-1,np.maximum(abs(y)-.94,0))
    # Sample the lateral wall on a regular grid. Vertices and centroids
    # within 2.5% of the radius give a conservative coverage estimate.
    pts=np.column_stack([x,y,z])
    pts=np.vstack([pts,pts[faces].mean(axis=1)])
    theta=np.arange(360)*np.pi/180
    yy,tt=np.meshgrid(np.linspace(-.93,.93,94),theta)
    truth=np.column_stack([np.sin(tt.ravel()),yy.ravel(),np.cos(tt.ravel())])
    tol=.025
    # Hash into cells of one tolerance, checking all adjacent cells.
    key=np.floor(pts/tol).astype(int)
    table={}
    for j,k in enumerate(key):
        table.setdefault(tuple(k),[]).append(j)
    def supported(v):
        a,b,c=np.floor(v/tol).astype(int)
        for da,db,dc in offsets:
            found=table.get((a+da,b+db,c+dc))
            if found and np.min(np.sum((pts[found]-v)**2,axis=1))<=tol**2:
                return True
        return False
    offsets=sorted(np.ndindex(3,3,3),key=lambda k:sum(abs(i-1) for i in k))
    offsets=[tuple(i-1 for i in off) for off in offsets]
    recall=np.mean([supported(v) for v in truth])
    precision=np.mean(error<=tol)
    print(folder.name,"median",np.median(error),"precision",precision,"coverage",recall,
          "F1",2*precision*recall/(precision+recall))
    assert np.median(error)<.01 and precision>.95 and recall>.9


def check(root):
    photos,project,pairs,align,dense,mesh,glb=[root/key for key in
        ("photos","project","pairs","align","dense","mesh","glb")]
    def run(*args):
        subprocess.run([sys.argv[1],*args],check=True)
    create(photos)
    run("import",photos,project,"--mode","turntable","--use-masks")
    assert read_project(project)["mode"]=="turntable"
    run("match-series",project,pairs,"--window","2","--loop","--use-masks")
    run("align",project,pairs,align,"--guide-masks")
    alignment=json.loads((align/"cameras.json").read_bytes())
    poses=alignment["cameras"]
    table=alignment["turntable"]
    assert table["requested"]=="hybrid" and table["validation_count"]>100
    if table["selected"]=="constrained":
        assert table["constrained_median_px"]<=table["free_median_px"]+1e-6
    assert sum(cam["registered"] for cam in poses)>=23
    for i,cam in enumerate(poses):
        if not cam["registered"]:
            continue
        r=np.array(cam["R"]).reshape(3,3)
        ref=np.array(poses[0]["R"]).reshape(3,3)
        angle=np.degrees(np.arccos(np.clip((np.trace(r@ref.T)-1)/2,-1,1)))
        expected=15*i+2*np.sin(i*1.7)
        assert abs(angle-min(expected,360-expected))<2,(i,angle,expected)
    run("dense",project,align,dense,"--use-masks","--patchmatch","--detail")
    run("mesh",project,align,dense,mesh,"--adaptive","--denoise")
    run("texture",project,align,dense,mesh,glb,"--size","1024")
    vertices,faces,image=validate(glb)
    assert len(faces)>5000 and image.size==(1024,1024)
    report=json.loads((glb/"texture.json").read_bytes())
    assert report["use_masks"] and report["photo_texels"]>.8*report["texels"]
    geometry(mesh,poses)
    # Simulate interruption just after the first atomic batch commit.
    cache=root/"cache"
    run("mesh",project,align,dense,root/"tsdf","--tsdf","--tsdf-cache",cache,"--denoise")
    geometry(root/"tsdf",poses)
    completed=next(cache.glob("*/0.bin"))
    partial=root/"partial"/completed.parent.name
    partial.mkdir(parents=True)
    shutil.copyfile(completed,partial/"0.bin")
    (partial/"1.bin.tmp-incomplete").write_bytes(b"unfinished")
    run("mesh",project,align,dense,root/"resumed","--tsdf","--tsdf-cache",partial.parent,"--denoise")
    report=json.loads((root/"resumed/mesh.json").read_bytes())
    assert report["batches"]>1 and report["reused_batches"]==1
    assert (root/"tsdf/mesh.ply").read_bytes()==(root/"resumed/mesh.ply").read_bytes()


if __name__=="__main__":
    if len(sys.argv)==3:
        path=Path(sys.argv[2])
        path.mkdir()
        check(path)
    else:
        with tempfile.TemporaryDirectory() as tmp:
            check(Path(tmp))
