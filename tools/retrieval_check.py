"""Replay candidate policies against cached exhaustive matching, without recomputing SIFT."""
import argparse
import csv
import json
from pathlib import Path
import subprocess
from time import perf_counter
import numpy as np
from PIL import Image
from uow import read_project

def descriptor(path):
    with Image.open(path) as im:
        im.draft("RGB",(128,128))
        rgb=np.asarray(im.convert("RGB").resize((64,64)),dtype=float)
    luminance=rgb.mean(axis=2)
    y,x=np.gradient(luminance)
    hist=[]
    for a in range(0,64,16):
        for b in range(0,64,16):
            tiles=np.s_[a:a+16,b:b+16]
            hist.extend(np.histogram(np.arctan2(y[tiles],x[tiles]),bins=8,range=(-np.pi,np.pi),
                                     weights=np.hypot(x[tiles],y[tiles]))[0])
    hist=np.sqrt(hist)
    return hist/max(1.,np.linalg.norm(hist))

def run(exe,project,series,root):
    views=read_project(project)["views"]
    n=len(views)
    with (series/"pairs.csv").open() as stream:
        pairs={(int(row["frame1"]),int(row["frame2"])):row for row in csv.DictReader(stream)}
    assert len(pairs)==n*(n-1)//2
    useful={k for k,v in pairs.items() if v["status"]=="EPIPOLAR_SUPPORT"}
    t=perf_counter()
    features=np.stack([descriptor(project/v["photo"]) for v in views])
    similarity=features@features.T
    np.fill_diagonal(similarity,-np.inf)
    nearest={tuple(sorted((i+1,int(j)+1))) for i,row in enumerate(similarity) for j in np.argsort(-row)[:5]}
    print("descriptor_seconds",perf_counter()-t)
    sequential={k for k in pairs if k[1]-k[0]<=5}
    root.mkdir()
    for name,selected in [("all",set(pairs)),("sequence",sequential),("global",nearest),("hybrid",nearest|sequential)]:
        folder=root/name
        folder.mkdir()
        for file in ("pairs.csv","observations.csv"):
            with (series/file).open() as src,(folder/file).open("w",newline="") as out:
                out.write(next(src))
                for line in src:
                    i,j,_=line.split(",",2)
                    if (int(i),int(j)) in selected: out.write(line)
        start=perf_counter()
        result=subprocess.run([exe,"align",project,folder,folder/"poses"],capture_output=True)
        row=dict(policy=name,pairs=len(selected),supported=len(useful&selected),align_s=perf_counter()-start)
        if result.returncode:
            row["error"]=result.stderr.decode(errors="replace")[:180]
        else:
            d=json.loads((folder/"poses/cameras.json").read_bytes())
            row.update(registered=sum(c["registered"] for c in d["cameras"]),median_px=d["median_error_px"])
        print(json.dumps(row))

if __name__=="__main__":
    parser=argparse.ArgumentParser()
    for arg in ("exe","project","series","root"): parser.add_argument(arg,type=Path)
    run(**vars(parser.parse_args()))
