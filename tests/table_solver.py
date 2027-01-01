"""One fixed camera, a partial arc about a tilted axis and stationary clutter."""
import json
import subprocess
import sys
import tempfile
from pathlib import Path
import numpy as np
from PIL import Image
from uow_file import write_project

angles=np.deg2rad([0,12,29,41,62,80,94,116])
axis=np.array([.12,1.,-.17])
axis/=np.linalg.norm(axis)
x,y,z=axis
cross=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
rng=np.random.default_rng(567)
cloud=rng.uniform(-.68,.68,(160,3))

def scene(root,wobble=0,static=False):
    views=[]
    observations=[]
    for i,a in enumerate(angles):
        r=np.eye(3)+np.sin(a)*cross+(1-np.cos(a))*cross@cross
        p=cloud@r.T+[0,wobble*(-1)**i,4.]
        uv=p[:,:2]*720/p[:,2:]+[359.5,239.5]
        if i:
            limit=160 if static else 30
            uv[:limit]=observations[0][:limit]
        observations.append(uv)
        name=f"{i}.png"
        Image.new("RGB",(720,480)).save(root/name)
        views.append(dict(photo=name,width=720,height=480,metadata=dict(orientation=1,equivalent_35mm=36)))
    write_project(root,dict(schema=2,mode="turntable",views=views))
    with (root/"pairs.csv").open("w") as pairs,(root/"observations.csv").open("w") as obs:
        pairs.write("frame1,frame2,features1,features2,mutual,f_inliers,h_inliers,status\n")
        obs.write("frame1,frame2,id1,id2,x1,y1,x2,y2,f_inlier,h_inlier\n")
        for j in range(1,len(angles)):
            for i in range(j):
                pairs.write(f"{i+1},{j+1},160,160,160,160,0,EPIPOLAR_SUPPORT\n")
                for n,((u,v),(s,t)) in enumerate(zip(observations[i],observations[j])):
                    obs.write(f"{i+1},{j+1},{n},{n},{u},{v},{s},{t},1,0\n")

def run(name,mode,error=None):
    p=subprocess.run([sys.argv[1],"align",root,root,root/name,"--solver",mode],capture_output=True,text=True)
    if error:
        assert p.returncode and error in p.stderr and not (root/name).exists(),p
        return
    assert p.returncode==0,p.stderr
    d=json.loads((root/name/"cameras.json").read_text())
    assert all(c["registered"] for c in d["cameras"])
    assert d["turntable"]["stationary_tracks"]==30
    return d

with tempfile.TemporaryDirectory() as temp:
    root=Path(temp)
    scene(root)
    for solver in ["free","constrained","hybrid"]:
        d=run(solver,solver)
        assert d["turntable"]["selected"]==("free" if solver=="free" else "constrained"),d["turntable"]
        if solver=="free":continue
        a=np.array([c["angle_rad"] for c in d["cameras"]])
        assert np.max(abs(a-a[0]-angles))<.001
        assert abs(a[d["seed"][0]-1])<1e-9
        assert abs(np.linalg.norm(d["turntable"]["axis"])-1)<1e-9
    scene(root,.1)
    assert run("wobble","hybrid")["turntable"]["selected"]=="free"
    run("mismatch","constrained","AXIS_MISMATCH")
    scene(root,static=True)
    run("still","hybrid","BACKGROUND_LOCK")
