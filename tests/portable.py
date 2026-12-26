"""Slint project creation, portable copy, selection and corrupt archive handling."""
from pathlib import Path
from PIL import Image
import json,os,subprocess,sys,tempfile,zipfile,shutil

def click(x,y):
    return ["--drag",str(x),str(y),str(x),str(y)]

def shot(*args,fields=None,ok=True):
    form=root/"form.json"
    if fields:
        form.write_text(json.dumps(fields,default=str))
        args=(*args,"--form",form)
    dest=root/"view.png"
    dest.unlink(missing_ok=True)
    p=subprocess.run([sys.argv[1],*args,"--snapshot",dest],timeout=45,capture_output=True,
                     env=dict(os.environ,SLINT_SCALE_FACTOR="1"))
    assert (p.returncode==0)==ok,(p.stdout,p.stderr)
    if ok: assert b"dialog=0" in p.stdout,p.stdout
    return p.stdout

with tempfile.TemporaryDirectory() as td:
    root=Path(td)
    photos=root/"Исходники"
    photos.mkdir()
    for i in range(4):
        im=Image.new("RGB",(32,32),"orange")
        im.putpixel((0,0),(0,0,0))
        im.save(photos/f"{i}.png")
        Image.new("L",(32,32),255).save(photos/f"{i}_msk.png")
    menu=click(24,12)
    apply=click(840,549)
    for table in (True,False):
        dest=root/str(table)
        result=shot(*menu,*click(70,46),*apply,*apply,fields=dict(target=dest,photos=photos,masks=photos,table=table))
        assert b"checked=4" in result,result
        info=json.loads((dest/"project.json").read_bytes())
        assert info["schema"]==3 and info["input"]["mode"]==("turntable" if table else "object")
        for group in ("images","masks"):
            archive=info["archives"][group]
            with zipfile.ZipFile(dest/"cache"/archive["file"]) as z:
                assert len(z.namelist())==4 and z.testzip() is None
                for path,record in archive["files"].items():
                    assert z.read(record["key"]+"/0")== (photos/Path(path).name).read_bytes()
    shutil.rmtree(photos)
    copy=root/"Копия 1"
    shot(dest,*menu,*click(65,130),*apply,fields=dict(target=copy))
    shutil.rmtree(dest)
    assert b"checked=4" in shot(copy)
    photo=click(302,13)
    hide=photo+click(345,157)+["--drag","735","300","800","360"]
    undo=photo+click(345,214)
    save=menu+click(70,102)
    shot(copy,*hide,*undo,*save)
    assert json.loads((copy/"project.json").read_bytes())["input"]["views"][0]["mask"].endswith("0_msk.png")
    shot(copy,*hide,*save)
    assert b"checked=4" in shot(copy)
    cfg=json.loads((copy/"project.json").read_bytes())
    assert "mask-" in cfg["input"]["views"][0]["mask"]
    broken=copy/"cache"/cfg["archives"]["images"]["file"]
    broken.write_bytes(broken.read_bytes()[:-32])
    shot(copy,ok=False)
