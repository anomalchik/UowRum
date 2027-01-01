"""Exercise actual Slint/winit rendering, Vulkan and UTF-8 paths."""
import ctypes
import json
import os
import struct
from pathlib import Path
import subprocess
import sys
import tempfile
from PIL import Image, ImageChops
from uow_file import make_uow,stored,message

def shot(name,*args,scale="1",ok=True,report=None):
    target=root/(name+".png")
    p=subprocess.run([sys.argv[1],*args,"--snapshot",target],timeout=25,stdout=subprocess.PIPE,
                     env=dict(os.environ,SLINT_SCALE_FACTOR=scale))
    assert (p.returncode==0)==ok
    if report:
        assert report in p.stdout,p.stdout
    if not ok:
        assert not target.exists()
        return
    with Image.open(target) as im:
        return im.convert("RGB")

with tempfile.TemporaryDirectory() as temp:
    root=Path(temp)/"窓 1"
    root.mkdir()
    a=shot("grid","--demo")
    b=shot("relief","--demo","--rotate")
    w,h=a.size
    assert w>=820 and h>=560
    area=(w//5,h//4,w//2,h*3//4)
    assert ImageChops.difference(a,b).crop(area).getbbox()
    Image.new("RGB",(200,200),(17,151,55)).save(root/"写真.png")
    project=root/"作業.uow"
    make_uow(project,[dict(photo="写真.png",width=200,height=200,metadata=dict(orientation=1))])
    # A scaled window is clamped when the screen is too small for it.
    fits=os.name!="nt" or (ctypes.windll.user32.GetSystemMetrics(0)>=w*1.5 and ctypes.windll.user32.GetSystemMetrics(1)>=h*1.5)
    photo=shot("project",project,scale="1.5",report=b"checked=1 included=0 selected=1 rows=2")
    assert not fits or (photo.width>=w*1.4 and photo.height>=h*1.4)
    assert photo.getpixel((photo.width*3//5,photo.height//2))==(17,151,55)
    empty=shot("empty")
    assert empty.getpixel((w*3//5,h//3))==empty.getpixel((w*3//5,h*2//3))
    # Two camera profiles, a full mask, an empty one and a partial one.
    # Filename selection is independent of the grouping order in the tree.
    image=Image.new("RGB",(200,200),(25,165,70))
    image.paste((30,110,75),(0,0,200,32))
    image.save(root/"部品.png")
    views=[]
    for i in range(4):
        mask=Image.new("L",(200,200),0 if i==2 else 255)
        if i==3:mask.paste(0,(0,0,100,200))
        mask.save(root/f"m{i}.png")
        views.append(dict(photo="部品.png",mask=f"m{i}.png",width=200,height=200,
                          metadata=dict(model=f"Model {i%2}",orientation=1,equivalent_35mm=35)))
    make_uow(project,views)
    raw=shot("view",project,"--shot","4",report=b"checked=4 included=3 selected=4 rows=6")
    overlay=shot("overlay",project,"--shot","4","--masks","--exclude","2",
                 report=b"checked=4 included=2 selected=4 rows=6")
    assert raw.getpixel((w//2,h//2))==(25,165,70)
    assert overlay.getpixel((w//2,h//2))==(116,75,46)
    assert raw.getpixel((w*2//3,h//2))==overlay.getpixel((w*2//3,h//2))
    assert ImageChops.difference(raw,overlay).crop((w//4,h-220,w,h-160)).getbbox()
    layout=root/"配置.txt"
    def drag(x,y,a,b):
        return ["--drag",str(x),str(y),str(a),str(b)]
    def click(x,y):
        return drag(x,y,x,y)
    shot("tick",project,*click(306,655),report=b"checked=4 included=2")
    shot("caption",project,*click(306,680),report=b"checked=4 included=3")
    shot("sizes",project,"--settings",layout,*drag(266,400,326,400),
         *drag(640,h-269,640,h-319),*drag(120,h-264,120,h-304))
    assert layout.read_text().split()==["1","1","0","324","276","296","1","ru"],layout.read_text()
    restored=shot("restored",project,"--settings",layout)
    assert restored.getpixel((326,300))==(31,32,34)
    layout.write_text("1 0 1 324 276 296")
    right=shot("right",project,"--settings",layout)
    assert right.getpixel((w-326,300))==(31,32,34)
    assert right.getpixel((w//3,h-100))!=raw.getpixel((w//3,h-100))
    # Old layout files have no language. Change it live, then reopen; Cancel changes nothing.
    settings=click(315,13)
    english=click(751,436)+click(690,492)
    shot("settings-cancel",project,"--settings",layout,*settings,*english,*click(690,557),report=b"language=ru vsync=1")
    shot("language",project,"--settings",layout,*settings,*english,*click(440,360),*click(594,557),
         report=b"language=en vsync=0")
    assert layout.read_text().split()==["1","0","1","324","276","296","0","en"],layout.read_text()
    shot("english",project,"--settings",layout,report=b"message=Project opened")
    shot("english-status",project,"--settings",layout,report=b"Accepted No majority")
    shot("side",project,"--settings",layout,*settings,*click(751,326),*click(751,356),*click(594,557),
         report=b"message=Settings applied")
    assert layout.read_text().split()[2]=="0"
    shot("axis","--demo",*click(w-92,225),report=b"yaw=1.5708")
    shot("cube","--demo",*drag(w-72,168,w-42,183),report=b"yaw=0.5")
    shot("profile",project,report=message("no_majority"))
    for v in views[:3]:
        v["metadata"].update(model="A",focal_mm=20)
    views[2]["metadata"]["focal_mm"]=20.04
    make_uow(project,views)
    shot("majority",project,report=message("differs",message("camera_model").decode()))
    poses=json.dumps(dict(cameras=[
        dict(file="部品.png",registered=i==0,R=[1,0,0,0,1,0,0,0,1],t=[1,2,3]) for i in range(4)])).encode()
    make_uow(project,views,{"poses/cameras.json":poses})
    shot("registration",project,report=b"registered=1 pairs=0")
    shot("stale",project,"--exclude","1",report=b"0: 2 ")
    image.save(root/"bad.jpg")
    for name in ("bad.jpg","部品.png"):
        bad=root/("cut"+Path(name).suffix)
        bad.write_bytes((root/name).read_bytes()[:-2])
        views[-1]["photo"]=bad.name
        make_uow(project,views)
        shot("truncated"+bad.suffix,project,report=message("bad_file"))
    views[-1]["photo"]="部品.png"
    make_uow(project,views)
    cloud=root/"dense.ply"
    cloud.write_text("ply\nformat ascii 1.0\nelement vertex 5\n"+
                     "".join(f"property double {k}\n" for k in "xyz")+
                     "".join(f"property uchar {k}\n" for k in ("red","green","blue"))+
                     "end_header\n"+"".join(f"{x} 0 0 30 90 170\n" for x in (-2,-1,0,1,2)))
    original=cloud.read_bytes()
    shot("points",cloud,"--exercise-edit",report=b"rectangle=3 deleted=3 undo=0 ellipse=1")
    cx,cy=(w+269)//2,(h+83)//2
    centre=drag(cx-20,cy-20,cx+20,cy+20)
    select=click(375,48)+centre
    before=shot("select",cloud,*select,report=b"layers=1 marked=1 removed=0")
    wide=shot("ellipse",cloud,*click(375,48),"--hold",*drag(cx-180,cy-60,cx+180,cy+60))
    diff=ImageChops.difference(before,wide)
    assert diff.crop((cx-175,cy-10,cx-160,cy+10)).getbbox()
    assert not diff.crop((cx-181,cy-61,cx-150,cy-40)).getbbox()
    deleted=shot("delete",cloud,*select,*click(474,48),report=b"layers=1 marked=0 removed=1")
    restored=shot("undo",cloud,*select,*click(474,48),*click(507,48),report=b"layers=1 marked=0 removed=0")
    counter=(182,118,253,138)
    assert ImageChops.difference(before,deleted).crop(counter).getbbox()
    assert not ImageChops.difference(before,restored).crop(counter).getbbox()
    shot("navigation",cloud,*drag(cx,cy,cx+80,cy),"--middle",*drag(cx,cy,cx+50,cy+60),
         report=b"yaw=0.5\r\npan=50,60" if os.name=="nt" else b"yaw=0.5\npan=50,60")
    shot("zoom-pan",cloud,*drag(266,400,326,400),*click(106,48),*drag(cx,cy,cx+35,cy+20),
         "--middle",*drag(cx,cy,cx+50,cy+60),*click(342,48),*drag(cx+65,cy+45,cx+95,cy+75),
         scale="1.5",report=b"marked=1 removed=0")
    shot("volume",cloud,*select,*click(145,13),*click(200,73),report=b"layers=1 marked=0 removed=4")
    shot("settings-menu",cloud,*click(145,13),*click(200,157),report=b"dialog=6 quality_step=3")
    shot("settings-pairs",cloud,*click(145,13),*click(200,101),report=b"dialog=6 quality_step=1")
    opened=shot("pair-list",cloud,*click(145,13),*click(200,101),*click(745,372))
    assert opened.getpixel((825,405))==(0x35,0x44,0x54),"a field covers the open list"
    # A preset fills the values of its stage; a value changed by hand makes it the user's own.
    matching=click(145,13)+click(200,101)
    quick=click(745,238)+click(745,268)
    usual=shot("usual",cloud,*matching,report=b"quality_step=1 preset=1")
    fast=shot("fast",cloud,*matching,*quick,report=b"quality_step=1 preset=0")
    assert ImageChops.difference(usual,fast).crop((636,294,800,320)).getbbox()
    own=shot("own",cloud,*matching,*quick,*click(745,306),*click(745,388),report=b"quality_step=1 preset=-1")
    assert ImageChops.difference(own,fast).crop((636,228,820,250)).getbbox()
    shot("usual-again",cloud,*matching,*quick,*click(745,238),*click(745,294),report=b"quality_step=1 preset=1")
    shot("settings-double",cloud,*click(950,72),*click(950,72),report=b"dialog=6 quality_step=5")
    # A concave outline captures the two neighbours but leaves the centre out.
    radius=int((h-142)*.47*.75)
    def lasso(dx=0,dy=0,modifier=None):
        outline=[(-radius,-40),(-30,-40),(-30,20),(30,20),(30,-40),(radius,-40),(radius,40),(-radius,40)]
        return click(408,48)+([modifier] if modifier else [])+["--stroke"," ".join(f"{cx+x+dx} {cy+y+dy}" for x,y in outline)]
    shot("lasso",cloud,*lasso(),report=b"marked=2 removed=0")
    shot("pan",cloud,"--middle",*drag(cx,cy,cx+50,cy+60),*lasso(50,60),
         *click(474,48),report=b"marked=0 removed=2")
    shot("line",cloud,*select,*click(408,48),*drag(cx,cy,cx+50,cy),report=b"marked=1 removed=0")
    combined=select+lasso(modifier="--ctrl")
    shot("add",cloud,*combined,report=b"marked=3 removed=0")
    shot("subtract",cloud,*combined,*click(342,48),"--shift",*centre,report=b"marked=2 removed=0")
    shot("subtract-lasso",cloud,*combined,*lasso(modifier="--shift"),report=b"marked=1 removed=0")
    shot("repeat",cloud,*select,"--ctrl",*centre,report=b"marked=1 removed=0")
    shot("pan-selected",cloud,*combined,"--middle",*drag(cx,cy,cx+70,cy+80),report=b"marked=3 removed=0")
    shot("replace",cloud,*combined,*select,report=b"marked=1 removed=0")
    assert cloud.read_bytes()==original
    make_uow(project,views*9,{"poses/sparse.ply":original,"dense/dense.ply":original},[("poses/sparse.ply",5),("dense/dense.ply",5)],stage=4)
    shot("tree",project,*click(110,128),report=b"layers=2")
    shot("collapse",project,*click(13,178),report=b"rows=11")
    shot("expand",project,*click(13,178),*click(13,178),report=b"rows=38")
    shot("scroll",project,*click(w-22,h-250),*click(340,h-200),
         report=b"checked=36 included=27 selected=9")
    # Rebuild from an edited plane, checking both the source and the hole in the result.
    plane=root/"平面"
    plane.mkdir()
    cameras,files=[],{}
    for i in range(2):
        Image.new("RGB",(160,160),(120,130,140)).save(plane/f"{i}.png")
        cam=dict(frame=i+1,registered=True,file=f"{i}.png",width=160,height=160,
                 fx=400,fy=400,cx=80,cy=80,R=[1,0,0,0,1,0,0,0,1],t=[.01*i,0,0])
        cameras.append(cam)
        files[f"dense/frame-{i+1}/depth.json"]=json.dumps(dict(schema=1,reference=i+1,**cam)).encode()
        files[f"dense/frame-{i+1}/depth.pfm"]=b"Pf\n160 160\n-1.0\n"+struct.pack("<f",4)*160**2
    files["poses/cameras.json"]=json.dumps(dict(schema=1,cameras=cameras)).encode()
    files["dense/dense.json"]=json.dumps(dict(schema=1,maps=2,detail=False,use_masks=False,points=141**2)).encode()
    header=original.split(b"end_header")[0].replace(b"\r\n",b"\n").replace(b"vertex 5",b"vertex 19881")
    data=header+b"end_header\n"+"".join(f"{x/100} {y/100} 4 30 90 170\n"
        for x in range(-70,71) for y in range(-70,71)).encode()
    files["dense/dense.ply"]=data
    flat=make_uow(plane/"平面.uow",[dict(photo=c["file"],width=160,height=160,metadata=dict(orientation=1)) for c in cameras],
                  files,[("dense/dense.ply",141**2)],stage=4)
    shot("rebuild",flat,*click(85,129),"--exercise-edit","--mesh-after-edit")
    mesh=json.loads(stored(flat,"/mesh/mesh.json"))
    assert mesh["excluded"]>0 and mesh["points"]+mesh["excluded"]==141**2
    vertices=stored(flat,"/mesh/mesh.ply").split(b"end_header\n",1)[1][:15*mesh["vertices"]]
    assert all(x*x+y*y>.06**2 for x,y,*_ in struct.iter_unpack("<fffBBB",vertices))
    model=root/"model.glb"
    model.write_bytes(stored(flat,"/export/model.glb"))
    assert model.read_bytes()[:4]==b"glTF"
    areas=click(342,48)+drag(cx-160,cy-100,cx,cy+100)+["--ctrl"]+drag(cx,cy-100,cx+160,cy+100)
    chosen=shot("faces",model,*areas)
    cleared=shot("clear-faces",model,*areas,"--shift",*drag(cx-170,cy-110,cx+170,cy+110),report=b"marked=0")
    assert ImageChops.difference(chosen,cleared).crop((cx-160,cy-100,cx+160,cy+100)).getbbox()
    polygon=click(408,48)+["--stroke",f"{cx-160} {cy-100} {cx+160} {cy-100} {cx+160} {cy+100} {cx-160} {cy+100}"]
    outlined=shot("lasso-model",model,*polygon)
    assert not ImageChops.difference(chosen,outlined).crop((cx-150,cy-90,cx+150,cy+90)).getbbox()
    shot("clear-lasso",model,*areas,*click(408,48),"--shift",*polygon[-2:],report=b"marked=0")
    assert stored(flat,"/dense/dense.ply")==data
    bad=root/"broken.ply"
    bad.write_bytes(b"invalid")
    shot("bad",bad,ok=False)
