"""Masked, uneven full turn on a fixed background, from JPEG to GLB."""
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image
from texture_cli import validate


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


def check(root):
    photos,project,pairs,align,dense,mesh,glb=[root/key for key in
        ("photos","project","pairs","align","dense","mesh","glb")]
    def run(*args):
        subprocess.run([sys.argv[1],*args],check=True)
    create(photos)
    run("import",photos,project,"--mode","turntable","--use-masks")
    assert json.loads((project/"project.json").read_bytes())["mode"]=="turntable"
    run("match-series",project,pairs,"--window","2","--loop","--use-masks")
    run("align",project,pairs,align,"--guide-masks")
    poses=json.loads((align/"cameras.json").read_bytes())["cameras"]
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


if __name__=="__main__":
    if len(sys.argv)==3:
        path=Path(sys.argv[2])
        path.mkdir()
        check(path)
    else:
        with tempfile.TemporaryDirectory() as tmp:
            check(Path(tmp))
