"""Check projection, masks, sRGB, handedness and a standalone GLB."""
import io
import json
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

from PIL import Image
from uow_file import write_project


def validate(folder):
    data = (folder/"model.glb").read_bytes()
    magic, version, length, size, kind = struct.unpack_from("<4sIII4s", data)
    assert (magic,version,length,kind) == (b"glTF",2,len(data),b"JSON") and size%4 == 0
    doc = json.loads(data[20:20+size])
    count, kind = struct.unpack_from("<I4s",data,20+size)
    binary = data[28+size:]
    assert count == len(binary) and count%4 == 0 and kind == b"BIN\0"
    assert 0 <= count-doc["buffers"][0]["byteLength"] <= 3
    assert "uri" not in doc["buffers"][0] and not doc["asset"]["extras"]["metricScaleKnown"]
    assert doc["materials"][0]["pbrMetallicRoughness"]["baseColorTexture"]["index"] == 0
    def view(i):
        v = doc["bufferViews"][i]
        off = v.get("byteOffset",0)
        assert off%4 == 0 and off+v["byteLength"] <= count
        return binary[off:off+v["byteLength"]]
    vertices = list(struct.iter_unpack("<8f",view(0)))
    faces = list(struct.iter_unpack("<3I",view(1)))
    assert len(vertices) == doc["accessors"][0]["count"]
    assert len(faces)*3 == doc["accessors"][3]["count"]
    assert all(0 <= u <= 1 and 0 <= v <= 1 and abs(nx*nx+ny*ny+nz*nz-1)<1e-5
               for _,_,_,nx,ny,nz,u,v in vertices)
    assert all(max(face)<len(vertices) for face in faces)
    png = view(doc["images"][0]["bufferView"])
    assert png == (folder/"texture.png").read_bytes()
    return vertices, faces, Image.open(io.BytesIO(png))


def plane(root):
    w = 128
    views, cams = [], []
    for i in range(2):
        name = f"{i}.png"
        photo = Image.new("RGB",(w,w))
        photo.paste((255,0,0),(0,0,w,64))
        photo.paste((0,0,255),(0,64,w,w))
        photo.paste((0,255,0),(0,0,40,w))
        photo.save(root/name)
        mask = Image.new("L",(w,w),255)
        mask.paste(0,(0,0,40,w))
        mask.save(root/f"m{i}.png")
        views.append(dict(photo=name,mask=f"m{i}.png",width=w,height=w,metadata=dict(orientation=1)))
        cam = dict(frame=i+1,registered=True,file=name,width=w,height=w,fx=100,fy=100,cx=63.5,cy=63.5,
                   R=[1,0,0,0,1,0,0,0,1],t=[.01*i,0,0])
        cams.append(cam)
        d = root/f"frame-{i+1}"
        d.mkdir()
        (d/"depth.json").write_text(json.dumps(dict(schema=1,reference=i+1,**cam)))
        (d/"depth.pfm").write_bytes(b"Pf\n128 128\n-1.0\n"+struct.pack("<f",4)*w*w)
    (root/"dense.json").write_text(json.dumps(dict(schema=1,maps=2,detail=False,use_masks=True)))
    write_project(root,dict(schema=2,mode="object",views=views))
    (root/"cameras.json").write_text(json.dumps(dict(schema=1,cameras=cams)))
    (root/"mesh.json").write_text(json.dumps(dict(schema=1,vertices=4,faces=2,maps=2)))
    ply = (b"ply\nformat binary_little_endian 1.0\nelement vertex 4\n"
           b"property float x\nproperty float y\nproperty float z\nproperty uchar red\n"
           b"property uchar green\nproperty uchar blue\nelement face 2\n"
           b"property list uchar int vertex_indices\nend_header\n")
    for x,y in [(-2,-2),(-2,2),(2,2),(2,-2)]:
        ply += struct.pack("<3f3B",x,y,4,33,33,33)
    ply += struct.pack("<B3IB3I",3,0,1,2,3,2,3,0)
    (root/"mesh.ply").write_bytes(ply)
    def run(dest,size,ok=False):
        p=subprocess.run([sys.argv[1],"texture",root,root,root,root,root/dest,"--size",size],capture_output=True)
        assert (p.returncode==0)==ok,p.stderr
    run("bad","300")
    run("bad","16384")
    run("result","256",True)
    run("result","256")
    vertices,faces,im=validate(root/"result")
    assert len(faces)==2 and im.size==(256,256)
    for x,y,z,nx,ny,nz,u,v in vertices:
        assert z==-4 and nz==1 and abs(x)==abs(y)==2
    for face in faces:
        a,b,c=[vertices[i] for i in face]
        assert (b[0]-a[0])*(c[1]-a[1])>(c[0]-a[0])*(b[1]-a[1])
        for weights in [(.3,.3,.4),(.15,.7,.15),(.7,.15,.15)]:
            x,y,_,_,_,_,u,v=[sum(w*p for w,p in zip(weights,col)) for col in zip(a,b,c)]
            color=im.getpixel((int(u*256),int(v*256)))
            assert color==((33,33,33) if x<-1 else (255,0,0) if y>0 else (0,0,255)),(x,y,color)
    assert im.getextrema()[1][1]<=40
    # Triangles smaller than a texel must not stay black.
    n = 220
    grid = ply[:ply.index(b"end_header\n")+11].replace(b"vertex 4",b"vertex %d" % (n+1)**2).replace(b"face 2",b"face %d" % (2*n*n))
    grid += b"".join(struct.pack("<3f3B",-.9+2.8*i/n,-1.9+3.8*j/n,4,33,33,33) for i in range(n+1) for j in range(n+1))
    for i in range(n):
        for j in range(n):
            a,b = i*(n+1)+j,(i+1)*(n+1)+j
            grid += struct.pack("<B3IB3I",3,a,a+1,b+1,3,b+1,b,a)
    small = root/"small"
    small.mkdir()
    (small/"mesh.ply").write_bytes(grid)
    (small/"mesh.json").write_text(json.dumps(dict(schema=1,vertices=(n+1)**2,faces=2*n*n,maps=2)))
    p=subprocess.run([sys.argv[1],"texture",root,root,root,small,root/"tiny","--size","256"],capture_output=True)
    assert p.returncode==0,p.stderr
    vertices,faces,im=validate(root/"tiny")
    im=im.convert("RGB")
    assert len(faces)==2*n*n
    for face in faces:
        points=[vertices[i] for i in face]
        u,v=(sum(p[k] for p in points)/3 for k in (6,7))
        r,_,b=im.getpixel((int(u*256),int(v*256)))
        y=sum(p[1] for p in points)/3
        assert max(r,b)>60,(points,r,b)
        assert abs(y)<.1 or (r>b)==(y>0)
    # A wall shown from close up gets more texels per unit of area than a distant one.
    for i in range(2):
        (root/f"frame-{i+1}"/"depth.pfm").write_bytes(b"Pf\n128 128\n-1.0\n"+(struct.pack("<f",4)*64+struct.pack("<f",16)*64)*w)
    header = grid[:grid.index(b"end_header\n")+11]
    header = header.replace(b"vertex %d" % (n+1)**2,b"vertex %d" % (2*(n+1)**2)).replace(b"face %d" % (2*n*n),b"face %d" % (4*n*n))
    walls = [header]
    for x0,x1,y0,z in [(-2.4,-.1,2,4),(.4,9.6,4,16)]:
        walls += [struct.pack("<3f3B",x0+(x1-x0)*i/n,-y0+2*y0*j/n,z,33,33,33) for i in range(n+1) for j in range(n+1)]
    for base in (0,(n+1)**2):
        for i in range(n):
            for j in range(n):
                a,b = base+i*(n+1)+j,base+(i+1)*(n+1)+j
                walls.append(struct.pack("<B3IB3I",3,a,a+1,b+1,3,b+1,b,a))
    both = root/"both"
    both.mkdir()
    (both/"mesh.ply").write_bytes(b"".join(walls))
    (both/"mesh.json").write_text(json.dumps(dict(schema=1,vertices=2*(n+1)**2,faces=4*n*n,maps=2)))
    p=subprocess.run([sys.argv[1],"texture",root,root,root,both,root/"walls","--size","512"],capture_output=True)
    assert p.returncode==0,p.stderr
    vertices,faces,_=validate(root/"walls")
    area,texels = [0,0],[0,0]
    for face in faces:
        a,b,c=[vertices[i] for i in face]
        far=a[2]<-10
        area[far]+=abs((b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]))
        texels[far]+=abs((b[6]-a[6])*(c[7]-a[7])-(b[7]-a[7])*(c[6]-a[6]))
    ratio=texels[0]/area[0]/(texels[1]/area[1])
    assert 8<ratio<32,ratio
    (root/"mesh.ply").write_bytes(ply[:-4]+struct.pack("<I",42))
    run("broken","256")
    assert not (root/"broken").exists()


if __name__=="__main__":
    with tempfile.TemporaryDirectory() as tmp:
        plane(Path(tmp))
