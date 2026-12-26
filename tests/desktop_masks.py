"""Create turntable masks in the window: preview, discard, apply and save."""
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import zipfile
import numpy as np
from PIL import Image
from turntable_cli import create
from uow_file import read_uow

def click(x,y):
    return (x,y,x,y)

def window(*actions,args=()):
    (root/"frame.png").unlink(missing_ok=True)
    cmd=[sys.argv[1],"--snapshot",root/"frame.png",*args,"--form",form]
    for a in actions:
        cmd+=["--drag",*map(str,a)]
    result=subprocess.run(cmd,timeout=90,capture_output=True,env=dict(os.environ,SLINT_SCALE_FACTOR="1"))
    assert result.returncode==0 and b"dialog=0" in result.stdout,(result.returncode,result.stderr,[l.decode() for l in result.stdout.splitlines() if l.startswith((b"dialog",b"checked"))])
    return result.stdout.decode()

menu=click(20,12)
save=(menu,click(70,101))
create_masks=(menu,click(70,186))
start=click(594,493)
accept=click(692,124)
discard=click(800,124)
with tempfile.TemporaryDirectory() as td:
    root=Path(td)
    photos=root/"фото"
    create(photos)
    truth=[np.asarray(Image.open(photos/f"{i:02}_msk.png"))>127 for i in range(24)]
    for p in photos.glob("*.png"):
        p.unlink()
    originals={p.name:p.read_bytes() for p in photos.iterdir()}
    Image.fromarray(np.random.default_rng(1701).integers(0,256,(320,480,3),dtype=np.uint8)).save(root/"пустой.png")
    form=root/"form.json"
    def fill(target):
        form.write_text(json.dumps(dict(photos=photos,empty=root/"пустой.png",target=target),default=str))
    new=(menu,click(70,46),click(640,400),menu,click(70,158),click(300,214))

    fill(root/"unused.uow")
    assert "message=Маски не изменены" in window(*new,*create_masks,start,discard)
    assert "message=Проверьте маски на снимках" in window(*new,*create_masks,start)
    # The command explains itself instead of failing in other modes.
    assert "Поворотный стол" in window(menu,click(70,46),click(470,400),*create_masks)

    for name,pick,quality in (("series",(),.85),("empty",(click(826,386),),.93)):
        target=root/name/"стол.uow"
        fill(target)
        window(*new,*create_masks,*pick,start,accept,*save)
        config=read_uow(target)
        assert config["revision"]>=2
        archive=config["archives"]["masks"]
        with zipfile.ZipFile(target.parent/"cache"/archive["file"]) as z:
            scores=[]
            for view,expected in zip(config["input"]["views"],truth):
                entry=archive["files"][view["mask"]]
                mask=np.asarray(Image.open(io.BytesIO(z.read(entry["key"]+"/0"))))>127
                scores.append((mask&expected).sum()/(mask|expected).sum())
        print(name,round(min(scores),3))
        assert len(scores)==24 and min(scores)>quality,scores
        assert "message=Проект открыт" in window(args=(target,))
    assert originals=={p.name:p.read_bytes() for p in photos.iterdir()}
