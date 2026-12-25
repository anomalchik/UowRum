"""Exercise actual Slint/winit rendering, Vulkan and UTF-8 paths."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from PIL import Image, ImageChops

def shot(name,*args,scale="1",ok=True):
    target=root/(name+".png")
    p=subprocess.run([sys.argv[1],*args,"--snapshot",target],timeout=25,
                     env=dict(os.environ,SLINT_SCALE_FACTOR=scale))
    assert (p.returncode==0)==ok
    if not ok:
        assert not target.exists()
        return
    with Image.open(target) as im:
        return im.convert("RGB")

with tempfile.TemporaryDirectory() as temp:
    root=Path(temp)/"Проверка окна"
    root.mkdir()
    a=shot("сетка")
    b=shot("рельеф","--rotate")
    w,h=a.size
    assert w>=820 and h>=560
    area=(w//5,h//4,w//2,h*3//4)
    assert ImageChops.difference(a,b).crop(area).getbbox()
    Image.new("RGB",(200,200),(17,151,55)).save(root/"кадр.png")
    (root/"project.json").write_text(json.dumps(dict(schema=2,mode="object",views=[
        dict(photo="кадр.png",width=200,height=200,metadata=dict(orientation=1))])))
    photo=shot("проект",root,scale="1.5")
    assert photo.width>=w*1.4 and photo.height>=h*1.4
    assert photo.getpixel((photo.width//3,photo.height//2))==(17,151,55)
    bad=root/"broken.ply"
    bad.write_bytes(b"invalid")
    shot("bad",bad,ok=False)
