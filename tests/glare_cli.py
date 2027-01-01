"""A highlight moving with the camera is avoided; white paint and matte surfaces stay."""
import json
import struct
import subprocess
import sys
import tempfile
from pathlib import Path
import numpy as np
from PIL import Image
from texture_cli import validate
from uow_file import write_project

W=160
F=120.
GRID=41

def linear(s):
    s=s/255
    return np.where(s<=.04045,s/12.92,((s+.055)/1.055)**2.4)

def encode(x):
    x=np.clip(x,0,1)
    return np.rint(255*np.where(x<=.0031308,12.92*x,1.055*x**(1/2.4)-.055)).astype(np.uint8)

def albedo(x,y):
    c=np.stack([.18+.06*np.sin(3*x),.12+.04*np.cos(4*y),.10+0*x],-1)
    c[(abs(x)<.35)&(abs(y)<.12)]=.8    # white lettering
    return c

def scene(root,glossy):
    root.mkdir()
    views,cams=[],[]
    v,u=np.indices((W,W))
    for i in range(9):
        tx=.25*(i-4)
        x=(u-(W-1)/2)/F*4-tx
        y=(v-(W-1)/2)/F*4
        color=albedo(x,y)
        if glossy:
            # Wide enough that the three frontal views of a point all contain it.
            color=color+(.7*np.exp(-((x+.8*tx)**2+y**2)/.18))[...,None]
        exposure=[1,.7,1.15,.85,1,.75,1.1,.9,1][i]
        name=f"{i}.png"
        Image.fromarray(encode(color*exposure)).save(root/name)
        views.append(dict(photo=name,width=W,height=W,metadata=dict(orientation=1)))
        cam=dict(frame=i+1,registered=True,file=name,width=W,height=W,fx=F,fy=F,cx=(W-1)/2,cy=(W-1)/2,
                 R=[1,0,0,0,1,0,0,0,1],t=[tx,0,0])
        cams.append(cam)
        d=root/f"frame-{i+1}"
        d.mkdir()
        (d/"depth.json").write_text(json.dumps(dict(schema=1,reference=i+1,**cam)))
        (d/"depth.pfm").write_bytes(f"Pf\n{W} {W}\n-1.0\n".encode()+struct.pack("<f",4)*W*W)
    axis=np.linspace(-1.2,1.2,GRID)
    ply=(f"ply\nformat binary_little_endian 1.0\nelement vertex {GRID**2}\n"
         "property float x\nproperty float y\nproperty float z\nproperty uchar red\n"
         f"property uchar green\nproperty uchar blue\nelement face {2*(GRID-1)**2}\n"
         "property list uchar int vertex_indices\nend_header\n").encode()
    for y in axis:
        for x in axis:
            ply+=struct.pack("<3f3B",x,y,4,33,33,33)
    for j in range(GRID-1):
        for i in range(GRID-1):
            a=j*GRID+i
            ply+=struct.pack("<B3IB3I",3,a,a+GRID,a+GRID+1,3,a+GRID+1,a+1,a)
    (root/"mesh.ply").write_bytes(ply)
    (root/"mesh.json").write_text(json.dumps(dict(schema=1,vertices=GRID**2,faces=2*(GRID-1)**2,maps=9)))
    (root/"dense.json").write_text(json.dumps(dict(schema=1,maps=9,detail=False,use_masks=False)))
    write_project(root,dict(schema=2,mode="object",views=views))
    (root/"cameras.json").write_text(json.dumps(dict(schema=1,cameras=cams)))

def bake(root,name,*options):
    subprocess.run([sys.argv[1],"texture",root,root,root,root,root/name,"--size","512",*options],
                   check=True,capture_output=True)
    vertices,faces,image=validate(root/name)
    pixels=linear(np.asarray(image).astype(float))
    p=np.array(vertices)[np.array(faces)].mean(axis=1)
    x,y=p[:,0],-p[:,1]
    return x,y,pixels[(p[:,7]*512).astype(int),(p[:,6]*512).astype(int)],json.loads((root/name/"texture.json").read_text())

with tempfile.TemporaryDirectory() as tmp:
    root=Path(tmp)
    scene(root/"glossy",True)
    scene(root/"matte",False)
    def error(result):
        x,y,color,_=result
        return np.abs(color-albedo(x,y)).mean(axis=1)
    plain,fixed=bake(root/"glossy","plain"),bake(root/"glossy","fixed","--reduce-glare")
    hot=error(plain)>.1
    print("glossy",error(plain)[hot].mean(),error(fixed)[hot].mean(),hot.sum(),fixed[3]["glare_vertices"])
    assert hot.sum()>100 and error(fixed)[hot].mean()<.35*error(plain)[hot].mean()
    x,y,color,_=fixed
    white=(abs(x)<.28)&(abs(y)<.06)
    assert white.sum()>20 and color[white].min()>.5
    assert plain[3]["glare_vertices"]==0 and not plain[3]["reduce_glare"]
    a,b=bake(root/"matte","plain"),bake(root/"matte","fixed","--reduce-glare")
    print("matte",error(a).mean(),error(b).mean(),b[3]["glare_vertices"])
    assert error(b).mean()<=error(a).mean()+.005 and b[3]["glare_vertices"]<.03*GRID**2
