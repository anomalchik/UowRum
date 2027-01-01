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
    root=Path(temp)/"Проверка окна"
    root.mkdir()
    a=shot("сетка","--demo")
    b=shot("рельеф","--demo","--rotate")
    w,h=a.size
    assert w>=820 and h>=560
    area=(w//5,h//4,w//2,h*3//4)
    assert ImageChops.difference(a,b).crop(area).getbbox()
    Image.new("RGB",(200,200),(17,151,55)).save(root/"кадр.png")
    (root/"project.json").write_text(json.dumps(dict(schema=2,mode="object",views=[
        dict(photo="кадр.png",width=200,height=200,metadata=dict(orientation=1))])))
    # A scaled window is clamped when the screen is too small for it.
    fits=os.name!="nt" or (ctypes.windll.user32.GetSystemMetrics(0)>=w*1.5 and ctypes.windll.user32.GetSystemMetrics(1)>=h*1.5)
    photo=shot("проект",root,scale="1.5",report=b"checked=1 included=0 selected=1 rows=2")
    assert not fits or (photo.width>=w*1.4 and photo.height>=h*1.4)
    assert photo.getpixel((photo.width*3//5,photo.height//2))==(17,151,55)
    empty=shot("пусто")
    assert empty.getpixel((w*3//5,h//3))==empty.getpixel((w*3//5,h*2//3))
    # Two camera profiles, a full mask, an empty one and a partial one.
    # Filename selection is independent of the grouping order in the tree.
    image=Image.new("RGB",(200,200),(25,165,70))
    image.paste((30,110,75),(0,0,200,32))
    image.save(root/"деталь.png")
    views=[]
    for i in range(4):
        mask=Image.new("L",(200,200),0 if i==2 else 255)
        if i==3:mask.paste(0,(0,0,100,200))
        mask.save(root/f"m{i}.png")
        views.append(dict(photo="деталь.png",mask=f"m{i}.png",width=200,height=200,
                          metadata=dict(model=f"Модель {i%2}",orientation=1,equivalent_35mm=35)))
    (root/"project.json").write_text(json.dumps(dict(schema=2,mode="object",views=views)))
    raw=shot("снимок",root,"--shot","4",report=b"checked=4 included=3 selected=4 rows=6")
    overlay=shot("маска",root,"--shot","4","--masks","--exclude","2",
                 report=b"checked=4 included=2 selected=4 rows=6")
    assert raw.getpixel((w//2,h//2))==(25,165,70)
    assert overlay.getpixel((w//2,h//2))==(116,75,46)
    assert raw.getpixel((w*2//3,h//2))==overlay.getpixel((w*2//3,h//2))
    assert ImageChops.difference(raw,overlay).crop((w//4,h-220,w,h-160)).getbbox()
    layout=root/"панели.txt"
    def drag(x,y,a,b):
        return ["--drag",str(x),str(y),str(a),str(b)]
    def click(x,y):
        return drag(x,y,x,y)
    shot("галочка",root,*click(306,655),report=b"checked=4 included=2")
    shot("подпись",root,*click(306,680),report=b"checked=4 included=3")
    shot("размеры",root,"--settings",layout,*drag(266,400,326,400),
         *drag(640,h-269,640,h-319),*drag(120,h-264,120,h-304))
    assert layout.read_text().split()==["1","1","0","324","276","296","1","ru"],layout.read_text()
    restored=shot("восстановлено",root,"--settings",layout)
    assert restored.getpixel((326,300))==(31,32,34)
    layout.write_text("1 0 1 324 276 296")
    right=shot("справа",root,"--settings",layout)
    assert right.getpixel((w-326,300))==(31,32,34)
    assert right.getpixel((w//3,h-100))!=raw.getpixel((w//3,h-100))
    # Old layout files have no language. Change it live, then reopen; Cancel changes nothing.
    settings=click(315,13)
    english=click(751,436)+click(690,492)
    shot("отмена-настроек",root,"--settings",layout,*settings,*english,*click(690,557),report=b"language=ru vsync=1")
    shot("язык",root,"--settings",layout,*settings,*english,*click(440,360),*click(594,557),
         report=b"language=en vsync=0")
    assert layout.read_text().split()==["1","0","1","324","276","296","0","en"],layout.read_text()
    shot("english",root,"--settings",layout,report=b"message=Project opened")
    shot("english-status",root,"--settings",layout,report=b"Accepted No majority")
    shot("сторона",root,"--settings",layout,*settings,*click(751,326),*click(751,356),*click(594,557),
         report=b"message=Settings applied")
    assert layout.read_text().split()[2]=="0"
    shot("ось","--demo",*click(w-92,225),report=b"yaw=1.5708")
    shot("куб","--demo",*drag(w-72,168,w-42,183),report=b"yaw=0.5")
    shot("профиль",root,report="Нет большинства".encode())
    for v in views[:3]:
        v["metadata"].update(model="A",focal_mm=20)
    views[2]["metadata"]["focal_mm"]=20.04
    (root/"project.json").write_text(json.dumps(dict(schema=2,mode="object",views=views)))
    shot("большинство",root,report="Отличие: Модель камеры".encode())
    (root/"cameras.json").write_text(json.dumps(dict(cameras=[
        dict(file="деталь.png",registered=i==0,R=[1,0,0,0,1,0,0,0,1],t=[1,2,3]) for i in range(4)])))
    shot("привязка",root,report=b"registered=1 pairs=0")
    shot("устарело",root,"--exclude","1",report=b"0: 2 ")
    (root/"cameras.json").unlink()
    image.save(root/"bad.jpg")
    for name in ("bad.jpg","деталь.png"):
        bad=root/("cut"+Path(name).suffix)
        bad.write_bytes((root/name).read_bytes()[:-2])
        views[-1]["photo"]=bad.name
        (root/"project.json").write_text(json.dumps(dict(schema=2,mode="object",views=views)))
        shot("обрыв"+bad.suffix,root,report="Повреждён файл".encode())
    views[-1]["photo"]="деталь.png"
    (root/"project.json").write_text(json.dumps(dict(schema=2,mode="object",views=views)))
    cloud=root/"dense.ply"
    cloud.write_text("ply\nformat ascii 1.0\nelement vertex 5\n"+
                     "".join(f"property double {k}\n" for k in "xyz")+
                     "".join(f"property uchar {k}\n" for k in ("red","green","blue"))+
                     "end_header\n"+"".join(f"{x} 0 0 30 90 170\n" for x in (-2,-1,0,1,2)))
    original=cloud.read_bytes()
    shot("точки",cloud,"--exercise-edit",report=b"rectangle=3 deleted=3 undo=0 ellipse=1")
    cx,cy=(w+269)//2,(h+83)//2
    centre=drag(cx-20,cy-20,cx+20,cy+20)
    select=click(375,48)+centre
    before=shot("выделить",cloud,*select,report=b"layers=1 marked=1 removed=0")
    wide=shot("эллипс",cloud,*click(375,48),"--hold",*drag(cx-180,cy-60,cx+180,cy+60))
    diff=ImageChops.difference(before,wide)
    assert diff.crop((cx-175,cy-10,cx-160,cy+10)).getbbox()
    assert not diff.crop((cx-181,cy-61,cx-150,cy-40)).getbbox()
    deleted=shot("удалить",cloud,*select,*click(474,48),report=b"layers=1 marked=0 removed=1")
    restored=shot("отменить",cloud,*select,*click(474,48),*click(507,48),report=b"layers=1 marked=0 removed=0")
    counter=(182,118,253,138)
    assert ImageChops.difference(before,deleted).crop(counter).getbbox()
    assert not ImageChops.difference(before,restored).crop(counter).getbbox()
    shot("навигация",cloud,*drag(cx,cy,cx+80,cy),"--middle",*drag(cx,cy,cx+50,cy+60),
         report=b"yaw=0.5\r\npan=50,60" if os.name=="nt" else b"yaw=0.5\npan=50,60")
    shot("масштаб-сдвиг",cloud,*drag(266,400,326,400),*click(106,48),*drag(cx,cy,cx+35,cy+20),
         "--middle",*drag(cx,cy,cx+50,cy+60),*click(342,48),*drag(cx+65,cy+45,cx+95,cy+75),
         scale="1.5",report=b"marked=1 removed=0")
    shot("объём",cloud,*select,*click(145,13),*click(200,73),report=b"layers=1 marked=0 removed=4")
    shot("настройки-меню",cloud,*click(145,13),*click(200,157),report=b"dialog=6 quality_step=3")
    shot("настройки-пары",cloud,*click(145,13),*click(200,101),report=b"dialog=6 quality_step=1")
    opened=shot("список-пар",cloud,*click(145,13),*click(200,101),*click(745,372))
    assert opened.getpixel((825,405))==(0x35,0x44,0x54),"a field covers the open list"
    # A preset fills the values of its stage; a value changed by hand makes it the user's own.
    matching=click(145,13)+click(200,101)
    quick=click(745,238)+click(745,268)
    usual=shot("обычные",cloud,*matching,report=b"quality_step=1 preset=1")
    fast=shot("быстрые",cloud,*matching,*quick,report=b"quality_step=1 preset=0")
    assert ImageChops.difference(usual,fast).crop((636,294,800,320)).getbbox()
    own=shot("свои",cloud,*matching,*quick,*click(745,306),*click(745,388),report=b"quality_step=1 preset=-1")
    assert ImageChops.difference(own,fast).crop((636,228,820,250)).getbbox()
    shot("снова-обычные",cloud,*matching,*quick,*click(745,238),*click(745,294),report=b"quality_step=1 preset=1")
    shot("настройки-двойной",cloud,*click(950,72),*click(950,72),report=b"dialog=6 quality_step=5")
    # A concave outline captures the two neighbours but leaves the centre out.
    radius=int((h-142)*.47*.75)
    def lasso(dx=0,dy=0,modifier=None):
        outline=[(-radius,-40),(-30,-40),(-30,20),(30,20),(30,-40),(radius,-40),(radius,40),(-radius,40)]
        return click(408,48)+([modifier] if modifier else [])+["--stroke"," ".join(f"{cx+x+dx} {cy+y+dy}" for x,y in outline)]
    shot("лассо",cloud,*lasso(),report=b"marked=2 removed=0")
    shot("сдвиг",cloud,"--middle",*drag(cx,cy,cx+50,cy+60),*lasso(50,60),
         *click(474,48),report=b"marked=0 removed=2")
    shot("линия",cloud,*select,*click(408,48),*drag(cx,cy,cx+50,cy),report=b"marked=1 removed=0")
    combined=select+lasso(modifier="--ctrl")
    shot("добавить",cloud,*combined,report=b"marked=3 removed=0")
    shot("вычесть",cloud,*combined,*click(342,48),"--shift",*centre,report=b"marked=2 removed=0")
    shot("вычесть-лассо",cloud,*combined,*lasso(modifier="--shift"),report=b"marked=1 removed=0")
    shot("повтор",cloud,*select,"--ctrl",*centre,report=b"marked=1 removed=0")
    shot("сдвиг-с-выбором",cloud,*combined,"--middle",*drag(cx,cy,cx+70,cy+80),report=b"marked=3 removed=0")
    shot("заменить",cloud,*combined,*select,report=b"marked=1 removed=0")
    assert cloud.read_bytes()==original
    (root/"sparse.ply").write_bytes(original)
    (root/"project.json").write_text(json.dumps(dict(schema=2,mode="object",views=views*9)))
    shot("дерево",root,*click(110,128),report=b"layers=2")
    shot("свернуть",root,*click(13,178),report=b"rows=11")
    shot("раскрыть",root,*click(13,178),*click(13,178),report=b"rows=38")
    shot("прокрутка",root,*click(w-22,h-250),*click(340,h-200),
         report=b"checked=36 included=27 selected=9")
    # Rebuild from an edited plane, checking both the source and the hole in the result.
    plane=root/"плоскость"
    plane.mkdir()
    cameras=[]
    for i in range(2):
        folder=plane/f"frame-{i+1}"
        folder.mkdir()
        Image.new("RGB",(160,160),(120,130,140)).save(plane/f"{i}.png")
        cam=dict(frame=i+1,registered=True,file=f"{i}.png",width=160,height=160,
                 fx=400,fy=400,cx=80,cy=80,R=[1,0,0,0,1,0,0,0,1],t=[.01*i,0,0])
        cameras.append(cam)
        (folder/"depth.json").write_text(json.dumps(dict(schema=1,reference=i+1,**cam)))
        (folder/"depth.pfm").write_bytes(b"Pf\n160 160\n-1.0\n"+struct.pack("<f",4)*160**2)
    (plane/"cameras.json").write_text(json.dumps(dict(schema=1,cameras=cameras)))
    (plane/"project.json").write_text(json.dumps(dict(schema=2,mode="object",views=[
        dict(photo=c["file"],width=160,height=160,metadata=dict(orientation=1)) for c in cameras])))
    (plane/"dense.json").write_text(json.dumps(dict(schema=1,maps=2,detail=False,use_masks=False,points=141**2)))
    header=original.split(b"end_header")[0].replace(b"\r\n",b"\n").replace(b"vertex 5",b"vertex 19881")
    data=header+b"end_header\n"+"".join(f"{x/100} {y/100} 4 30 90 170\n"
        for x in range(-70,71) for y in range(-70,71)).encode()
    (plane/"dense.ply").write_bytes(data)
    shot("перестроить",plane,plane/"dense.ply","--exercise-edit","--mesh-after-edit")
    result,=plane.glob("surface-*")
    mesh=json.loads((result/"mesh/mesh.json").read_bytes())
    assert mesh["excluded"]>0 and mesh["points"]+mesh["excluded"]==141**2
    vertices=(result/"mesh/mesh.ply").read_bytes().split(b"end_header\n",1)[1][:15*mesh["vertices"]]
    assert all(x*x+y*y>.06**2 for x,y,*_ in struct.iter_unpack("<fffBBB",vertices))
    assert (result/"export/model.glb").read_bytes()[:4]==b"glTF"
    model=result/"export/model.glb"
    areas=click(342,48)+drag(cx-160,cy-100,cx,cy+100)+["--ctrl"]+drag(cx,cy-100,cx+160,cy+100)
    chosen=shot("грани",model,*areas)
    cleared=shot("снять-грани",model,*areas,"--shift",*drag(cx-170,cy-110,cx+170,cy+110),report=b"marked=0")
    assert ImageChops.difference(chosen,cleared).crop((cx-160,cy-100,cx+160,cy+100)).getbbox()
    polygon=click(408,48)+["--stroke",f"{cx-160} {cy-100} {cx+160} {cy-100} {cx+160} {cy+100} {cx-160} {cy+100}"]
    outlined=shot("лассо-модель",model,*polygon)
    assert not ImageChops.difference(chosen,outlined).crop((cx-150,cy-90,cx+150,cy+90)).getbbox()
    shot("снять-лассо",model,*areas,*click(408,48),"--shift",*polygon[-2:],report=b"marked=0")
    assert (plane/"dense.ply").read_bytes()==data
    bad=root/"broken.ply"
    bad.write_bytes(b"invalid")
    shot("bad",bad,ok=False)
