"""Reopen between stages, edit cloud, move project and export a textured mesh."""
import json
import os
import re
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import zipfile
import numpy as np
from PIL import Image
from turntable_cli import create
from texture_cli import validate
from uow_file import read_uow,write_uow

def click(x,y):
    return (x,y,x,y)

def window(*actions,new=False,progress=None):
    image=root/"frame.png"
    image.unlink(missing_ok=True)
    args=[sys.argv[1],"--snapshot",image]
    if progress:
        partial=root/f"partial-{progress}.png"
        args+=["--progress-snapshot",partial]
    if not new:
        args.append(project/filename)
    args+=["--form",form]
    for a in actions:
        args+=["--drag",*map(str,a)]
    result=subprocess.run(args,timeout=210,capture_output=True,env=dict(os.environ,SLINT_SCALE_FACTOR="1"))
    print(result.returncode,[l.decode() for l in result.stdout.splitlines() if l.startswith((b"dialog",b"goal"))],result.stderr[-500:])
    assert result.returncode==0 and b"dialog=0" in result.stdout
    if progress:
        match=re.search(rb"progress=(\d+):(\d+)",result.stdout)
        assert match and int(match[1])==progress,result.stdout
        with Image.open(partial) as frame:
            x=8+round((progress-1)*(frame.width-12)/6)
            width=round((frame.width-12)/6)-4
            row=[frame.getpixel((x+i,72))[:3] for i in range(width)]
            filled=row.count((243,162,65))
            assert abs(filled-width*int(match[2])/1000)<3
            assert row[3]==(243,162,65) and row[-4]==(133,139,147)
    return result.stdout

def config():
    return read_uow(project/filename)

def check_pyramids(image):
    archive=config()["archives"]["cameras"]
    item=next(v for k,v in archive["files"].items() if k.endswith("/cameras.json"))
    with zipfile.ZipFile(project/"cache"/archive["file"]) as z:
        cameras=json.loads(z.read(item["key"]+"/0"))["cameras"]
    rotations=np.array([c["R"] for c in cameras]).reshape(-1,3,3)
    centres=np.array([-r.T@c["t"] for r,c in zip(rotations,cameras)])
    origin=centres.mean(axis=0)
    radius=1.15*np.linalg.norm(centres-origin,axis=1).max()
    spacing=np.linalg.norm(centres[:,None]-centres,axis=2)
    depth=np.clip(.55*np.sort(np.sort(spacing)[:,1])[len(centres)//2],.06*radius,.14*radius)
    c,s=np.cos(.25),np.sin(.25)
    a,b=np.cos(-.84),np.sin(-.84)
    projection=np.array([[c,0,s],[b*s,a,-b*c]])*(.47*441/radius)
    pixels=np.asarray(image)
    hits=0
    for cam,r,centre in zip(cameras,rotations,centres):
        for x in (-.5,cam["width"]-.5):
            for y in (-.5,cam["height"]-.5):
                ray=np.array([(x-cam["cx"])/cam["fx"],(y-cam["cy"])/cam["fy"],1])
                u,v=np.rint([774.5,328.5]+projection@(centre-origin+depth*(r.T@ray))).astype(int)
                hits+=bool((pixels[v-2:v+3,u-2:u+3,:3]>135).any())
    assert hits>=.95*4*len(cameras),hits

with tempfile.TemporaryDirectory() as td:
    root=Path(td)
    photos=root/"фото"
    create(photos)
    project=root/"Обход"
    filename="Сцена 1.uow"
    form=root/"form.json"
    form.write_text(json.dumps(dict(photos=photos,masks=photos,target=project/filename),default=str))
    menu=click(20,12)
    model=click(234,13)
    save=click(70,101)
    apply=click(840,510)
    play=click(612,48)
    matched=window(menu,click(70,46),click(640,400),click(775,345),click(53,100),click(100,126),apply,apply,
                   play,menu,save,new=True,progress=1)
    shutil.rmtree(photos)
    assert b"goal=1 completed=1" in matched and b"camera_scene=1 pins=24" in matched
    assert b"registered=24 pairs=48" in matched and b"camera_scene=1 pins=24" in window()
    with Image.open(root/"frame.png") as image:
        assert image.getpixel((110,72))[:3]==(87,199,137)
        assert image.getpixel((320,72))[:3]==(133,139,147)
        assert sum(image.getpixel((320,y))[:3]==(133,139,147) for y in range(68,77))==5
        check_pyramids(image)
    assert config()["runs"][0]["stage"]==1 and not config()["layers"]
    assert "sparse" not in config()["archives"]
    assert b"camera_scene=0 pins=24" in window(click(320,72),play)
    before=config()
    assert before["runs"][0]["stage"]==2
    assert b"goal=3 completed=3" in window(click(530,72),play,progress=3)
    maps=config()
    assert len(maps["layers"])==1 and "depth" in maps["archives"] and "dense" not in maps["archives"]
    assert b"goal=4 completed=4" in window(click(740,72),play)
    dense=config()
    assert len(dense["runs"])==1 and dense["runs"][0]["stage"]==4
    assert maps["archives"]["depth"]==dense["archives"]["depth"]
    assert before["archives"]["matches"]==dense["archives"]["matches"]
    window(click(85,154),click(375,48),(745,314,795,364),click(474,48),menu,save)
    assert config()["layers"][1]["erased"]
    project=project.rename(root/"Перенос")
    assert b"goal=5 completed=5" in window(click(85,154),click(950,72),play,progress=5)
    surface=config()["runs"][-1]
    assert surface["stage"]==5 and len(config()["layers"])==3
    assert b"goal=1 completed=5" in window()
    assert b"completed=4" in window(click(85,154),click(507,48))
    assert b"goal=6 completed=6" in window(click(1150,72),play,progress=6)
    with Image.open(root/"frame.png") as image:
        colors=[image.getpixel((x,72))[:3] for x in (110,320,530,740,950,1150)]
        assert all(c==(87,199,137) for c in colors),colors
    data=config()
    assert data["runs"][-1]["id"]==surface["id"]
    assert data["runs"][-1]["status"]=="done" and data["runs"][-1]["source"]==dense["layers"][1]["id"]
    archive=data["archives"]["models"]
    with zipfile.ZipFile(project/"cache"/archive["file"]) as z:
        assert z.testzip() is None
        item=next(v for k,v in archive["files"].items() if k.endswith("mesh.json"))
        assert json.loads(z.read(item["key"]+"/0"))["excluded"]>0
    glb=click(80,204)
    window(glb,click(342,48),(710,234,830,279),model,click(290,185),model,click(290,241),menu,save)
    placement=config()["layers"][-1]["placement"]
    assert placement["shift"]!=[0,0,0]
    window(glb,model,click(290,325),model,click(290,269),menu,save)
    assert config()["layers"][-1]["placement"]==placement
    window(glb,model,click(290,381))
    out,=project.glob("model-*.glb")
    out.rename(root/"model.glb")
    atlas=data["archives"]["textures"]
    with zipfile.ZipFile(project/"cache"/atlas["file"]) as z:
        record=next(iter(atlas["files"].values()))
        (root/"texture.png").write_bytes(b"".join(z.read(n) for n in z.namelist() if n.startswith(record["key"]+"/")))
    vertices,faces,_=validate(root)
    with zipfile.ZipFile(project/"cache"/archive["file"]) as z:
        item=next(v for k,v in archive["files"].items() if k.endswith("model.glb"))
        (root/"model.glb").write_bytes(b"".join(z.read(n) for n in z.namelist() if n.startswith(item["key"]+"/")))
    original,indices,_=validate(root)
    assert faces==indices
    rotation=np.array(placement["rows"])
    np.testing.assert_allclose(rotation@rotation.T,np.eye(3),atol=1e-10)
    np.testing.assert_allclose(np.array(original)[:,:3]@rotation.T+placement["shift"],np.array(vertices)[:,:3],atol=1e-6)
    # Previous releases counted maps and fusion as one step.
    legacy=config()
    for run in legacy["runs"]:
        del run["pipeline"]
        if run["stage"]>=4:
            run["stage"]-=1
    filename="project.json"
    (project/filename).write_text(json.dumps(legacy))
    form.write_text(json.dumps(dict(target=project/"converted.uow"),default=str))
    assert b"completed=6" in window(menu,save)
    filename="converted.uow"
    assert [r["stage"] for r in config()["runs"]]==[4,6]
    # Toggling a shot off invalidates completed stages; toggling it back restores all 6 without recomputation.
    assert b"completed=0" in window(click(290,655))
    assert b"completed=6" in window(click(290,655),click(290,655))
    # Clearing temporary cache keeps the active layer usable and restores others on demand.
    cleaned=window(glb,menu,click(70,214),click(85,154))
    assert b"layers=4" in cleaned and b"completed=6" in cleaned
    # Parameters recorded by previous releases do not invalidate finished stages.
    recent=config()
    earlier=config()
    for item in [*earlier["runs"],earlier["quality"]]:
        for key in ("photoSide","lens","matchRatio","guided","sparseViews","depthSide","depthSources","depthRounds",
                    "denseViews","meshCell","refineSide","smooth"):
            item.pop(key,None)
        item.update(refineFocal=False,maxFeatures=0,denoise=True,meshDetail=1)
    earlier["quality"].update(match=1,depth=2)
    write_uow(project/filename,earlier)
    assert b"completed=6" in window()
    earlier["quality"].update(meshDetail=0)
    write_uow(project/filename,earlier)
    assert b"completed=4" in window()
    write_uow(project/filename,recent)
    # Double-clicking stage 6 opens its individual dialog; choosing 1024 and clicking OK persists into .uow.
    assert b"completed=5" in window(click(1150,72),click(1150,72),click(720,414),click(720,444),click(440,448),click(594,511),menu,save)
    changed=config()
    assert changed["quality"]["texture"]==1024 and changed["quality"]["reduceGlare"]
    # A new texture size reuses the mesh.
    def crc(run,name):
        return next(a["files"][run["id"]+"/"+name]["crc"] for a in config()["archives"].values()
                    if run["id"]+"/"+name in a["files"])
    old=changed["runs"][-1]
    assert b"goal=6 completed=6" in window(click(1150,72),play)
    changed=config()
    textured=changed["runs"][-1]
    assert textured["id"]!=old["id"] and textured["texture"]==1024 and textured["reduceGlare"] and "parent" not in textured
    assert crc(textured,"mesh/mesh.ply")==crc(old,"mesh/mesh.ply")
    # New matching parameters invalidate every stage.
    changed["quality"].update(refine=1,maxFeatures=1500,sparseLimit=300,depthSide=800,denseLimit=5000)
    write_uow(project/filename,changed)
    assert b"goal=4 completed=4" in window(click(740,72),play)
    limited=config()
    run=limited["runs"][-1]
    assert run["stage"]==4 and run["depthSide"]==800 and "detail" not in run
    def member(group,name):
        archive=limited["archives"][group]
        entry=archive["files"][run["id"]+"/"+name]
        with zipfile.ZipFile(project/"cache"/archive["file"]) as z:
            blocks=sum(n.startswith(entry["key"]+"/") for n in z.namelist())
            return b"".join(z.read(f"{entry['key']}/{i}") for i in range(blocks))
    for group,name,count in (("sparse","poses/sparse.ply",300),("dense","dense/dense.ply",5000)):
        header,body=member(group,name).split(b"end_header\n",1)
        assert f"element vertex {count}\n".encode() in header and body.count(b"\n")==count
    pairs=member("matches","pairs/pairs.csv").decode().splitlines()[1:]
    assert max(int(n) for line in pairs for n in line.split(",")[2:4])==1500
    # A new fusion limit reuses poses and maps; a new sparse limit reuses poses only.
    parent=run
    for goal,x,key,count,kept in ((4,740,"denseLimit",4000,"depth.pfm"),(2,320,"sparseLimit",200,"landmarks.csv")):
        limited["quality"][key]=count
        write_uow(project/filename,limited)
        assert f"completed={goal-1}".encode() in window()
        assert f"goal={goal} completed={goal}".encode() in window(click(x,72),play)
        limited=config()
        run=limited["runs"][-1]
        assert run["id"]!=parent["id"] and run["stage"]==goal and run[key]==count and "parent" not in run
        names=[n.partition("/")[2] for a in limited["archives"].values() for n in a["files"]
               if n.startswith(run["id"]+"/") and n.endswith(kept)]
        assert names and all(crc(run,n)==crc(parent,n) for n in names)
        name=("dense","dense/dense.ply") if goal==4 else ("sparse","poses/sparse.ply")
        assert f"element vertex {count}\n".encode() in member(*name)
    # Another calibration needs new poses, but the photographs are not compared again unless the user wants it.
    total=len(member("matches","pairs/pairs.csv").splitlines())-1 if "pairs/pairs.csv" in str(limited["archives"]["matches"]) else 0
    for again in (False,True):
        limited["quality"].update(lens=0 if again else 1,rematch=again)
        write_uow(project/filename,limited)
        assert b"goal=1 completed=1" in window(click(110,72),play)
        limited=config()
        run=limited["runs"][-1]
        assert run["stage"]==1 and total and run["reusedPairs"]==(0 if again else total),run
