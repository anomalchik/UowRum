"""Exercise actual Slint/winit rendering, Vulkan and UTF-8 paths."""
import json
import os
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
    photo=shot("проект",root,scale="1.5",report=b"checked=1 included=0 selected=1 rows=2")
    assert photo.width>=w*1.4 and photo.height>=h*1.4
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
    assert ImageChops.difference(raw,overlay).crop((w//4,h-136,w,h-46)).getbbox()
    bad=root/"broken.ply"
    bad.write_bytes(b"invalid")
    shot("bad",bad,ok=False)
