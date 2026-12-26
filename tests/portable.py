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
    masks=root/"замена"
    masks.mkdir()
    Image.new("L",(32,32),128).save(masks/"pre_1_end.png")
    result=shot(copy,*click(53,116),*apply,*apply,*save,
                fields=dict(masks=masks,pattern="pre_{stem}_end.png"))
    assert "Пропущено: 3".encode() in result and "Заменить: 1".encode() in result,result
    assert json.loads((copy/"project.json").read_bytes())["input"]["views"][1]["mask"].endswith("pre_1_end.png")
    shot(copy,*menu,*click(115,157),*click(288,158),*click(700,549))
    from PIL import ImageChops
    def tooltip(x):
        shot(copy,"--hover",str(x),"116")
        with Image.open(root/"view.png") as im:
            return im.convert("RGB").crop((8,134,120,158))
    assert ImageChops.difference(tooltip(20),tooltip(53)).getbbox()
    # Identical names and geometry from different directories remain independent.
    header=("ply\nformat ascii 1.0\nelement vertex 5\n"+
            "".join(f"property double {k}\n" for k in "xyz")+
            "".join(f"property uchar {k}\n" for k in ("red","green","blue"))+"end_header\n")
    for i in range(2):
        folder=root/f"source{i}"
        folder.mkdir()
        file=folder/"points.ply"
        file.write_text(header+"".join(f"{x} 0 0 45 100 102\n" for x in range(5)))
        actions=click(342,48)+["--drag","765","326","784","356"]+click(474,48) if not i else []
        shot(copy,file,*actions,*save)
        file.unlink()
    assert b"layers=2 marked=0 removed=1" in shot(copy,*click(80,145))
    assert b"layers=2 marked=0 removed=0" in shot(copy,*click(80,170))
    current=json.loads((copy/"project.json").read_bytes())
    assert current["layers"][0]["id"]!=current["layers"][1]["id"]
    assert current["archives"]["images"]==cfg["archives"]["images"]
    # Save As migrates schema 2 without writing to its sources.
    old=root/"legacy"
    old.mkdir()
    image=Image.new("RGB",(20,20))
    image.putpixel((0,0),(255,255,255))
    image.save(old/"a.png")
    legacy=json.dumps(dict(schema=2,mode="object",views=[dict(photo="a.png",width=20,height=20,
                      metadata=dict(orientation=1,equivalent_35mm=35))]))
    (old/"project.json").write_text(legacy)
    dest=root/"migrated"
    shot(old,*menu,*click(65,130),*apply,fields=dict(target=dest))
    assert (old/"project.json").read_text()==legacy and not (old/"cache").exists()
    shutil.rmtree(old)
    assert b"checked=1 included=1" in shot(dest)
    shot(dest,"--exclude","1",*save)
    assert b"checked=1 included=0" in shot(dest)
    broken=copy/"cache"/cfg["archives"]["images"]["file"]
    broken.write_bytes(broken.read_bytes()[:-32])
    shot(copy,ok=False)
