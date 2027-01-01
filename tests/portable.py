"""Slint project creation, portable copy, selection and corrupt archive handling."""
from pathlib import Path
from PIL import Image
from uow_file import read_uow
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
        im=Image.new("RGB",(32,32),["white","black","orange","orange"][i])
        im.putpixel((0,0),(90,90,90))
        im.save(photos/f"{i}.png")
        Image.new("L",(32,32),255).save(photos/f"{i}_msk.png")
    menu=click(24,12)
    apply=click(840,510)
    masks_btn=click(53,100)+click(100,126)
    create=menu+click(70,46)
    save=menu+click(70,102)
    empty=root/"Улица.uow"
    assert b"checked=0" in shot(*create,*click(814,400),*save,fields=dict(target=""))
    assert not empty.exists()
    shot(*create,*click(814,400),*save,fields=dict(target=empty))
    assert read_uow(empty)["input"]["mode"]=="environment"
    assert b"checked=0" in shot(empty)
    draft=create+click(814,400)+click(775,345)
    assert b"checked=4" in shot(*draft,*create,*click(466,400),*click(655,440),fields=dict(photos=photos))
    assert b"checked=0" in shot(*draft,*create,*click(466,400),*click(501,440),fields=dict(photos=photos))
    # Saving through the unsaved-project prompt must finish before switching modes.
    saved=root/"Черновик.uow"
    assert b"checked=0" in shot(*draft,*create,*click(466,400),*click(776,440),
                              fields=dict(photos=photos,target=saved))
    assert b"checked=4" in shot(saved)
    # A packed copy leaves the project unsaved and opens from a folder of its own.
    packed=root/"Передача.uowz"
    shot(saved,*menu,*click(70,130),fields=dict(target=packed))
    with zipfile.ZipFile(packed) as z:
        assert z.testzip() is None
        names=z.namelist()
        assert "Передача.uow" in names and any(n.startswith("cache/images-") for n in names),names
    for _ in range(2): assert b"checked=4" in shot(packed)
    assert (root/"Передача/Передача.uow").is_file() and not (root/"Передача 2").exists()
    for table in (True,False):
        dest=root/f"{table}.uow"
        result=shot(*create,*click(640 if table else 466,400),*click(775,345),*masks_btn,*apply,*apply,
                    *save,fields=dict(target=dest,photos=photos,masks=photos))
        assert b"checked=4" in result,result
        info=read_uow(dest)
        assert info["schema"]==3 and info["input"]["mode"]==("turntable" if table else "object")
        for group in ("images","masks"):
            archive=info["archives"][group]
            with zipfile.ZipFile(root/"cache"/archive["file"]) as z:
                assert len(z.namelist())==4 and z.testzip() is None
                for path,record in archive["files"].items():
                    assert z.read(record["key"]+"/0")== (photos/Path(path).name).read_bytes()
    with Image.open(root/"view.png") as image:
        for x in (297,415):
            badge=image.crop((x,647,x+38,665)).convert("RGB")
            assert badge.getpixel((2,2))==(23,26,30)
            # No EXIF focal length: the red validation cross and grey camera must both remain visible.
            assert any(r>180 and r>g+40 for _,(r,g,b) in badge.crop((0,0,18,18)).getcolors())
            assert any(b>160 for _,(r,g,b) in badge.crop((22,3,35,15)).getcolors())
    shutil.rmtree(photos)
    copy=root/"Копия 1.uow"
    # A file in place of a directory makes publication fail. Keep the current project.
    prior=dest.read_bytes()
    failure=shot(dest,*menu,*click(65,130),fields=dict(target=empty/"blocked.uow"))
    assert "Не удалось сохранить проект".encode() in failure and b"checked=4" in failure
    assert dest.read_bytes()==prior
    shot(dest,*menu,*click(65,130),fields=dict(target=copy))
    assert not (root/"project.json").exists()
    assert read_uow(copy)["archives"]["images"]["file"]!=info["archives"]["images"]["file"]
    dest.unlink()
    for archive in info["archives"].values():
        (root/"cache"/archive["file"]).unlink()
    assert b"checked=4" in shot(copy)
    hide=click(1115,92)+["--drag","735","300","800","360"]
    undo=click(1179,92)
    shot(copy,*hide,*undo,*save)
    assert read_uow(copy)["input"]["views"][0]["mask"].endswith("0_msk.png")
    shot(copy,*hide,*save)
    assert b"checked=4" in shot(copy)
    cfg=read_uow(copy)
    assert "mask-" in cfg["input"]["views"][0]["mask"]
    masks=root/"замена"
    masks.mkdir()
    Image.new("L",(32,32),128).save(masks/"pre_1_end.png")
    result=shot(copy,*masks_btn,*apply,*apply,*save,
                fields=dict(masks=masks,pattern="pre_{stem}_end.png"))
    assert "Пропущено: 3".encode() in result and "Заменить: 1".encode() in result,result
    assert read_uow(copy)["input"]["views"][1]["mask"].endswith("pre_1_end.png")
    shot(copy,*menu,*click(115,157),*click(288,186),*click(712,510))
    from PIL import ImageChops
    def tooltip(x):
        shot(copy,"--hover",str(x),"100")
        with Image.open(root/"view.png") as im:
            return im.convert("RGB").crop((8,118,120,142))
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
        actions=click(342,48)+["--drag","765","318","784","348"]+click(474,48) if not i else []
        shot(copy,file,*actions,*save)
        file.unlink()
    assert b"layers=2 marked=0 removed=1" in shot(copy,*click(80,129))
    assert b"layers=2 marked=0 removed=0" in shot(copy,*click(80,154))
    current=read_uow(copy)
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
    dest=root/"migrated.uow"
    shot(old,*menu,*click(65,130),fields=dict(target=dest))
    assert (old/"project.json").read_text()==legacy and not (old/"cache").exists()
    shutil.rmtree(old)
    assert b"checked=1 included=1" in shot(dest)
    shot(dest,"--exclude","1",*save)
    assert b"checked=1 included=0" in shot(dest)
    broken=root/"cache"/cfg["archives"]["images"]["file"]
    broken.write_bytes(broken.read_bytes()[:-32])
    shot(copy,ok=False)
