"""Reopen between stages, edit cloud, move project and export a textured mesh."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import zipfile
import numpy as np
from turntable_cli import create
from texture_cli import validate

def click(x,y):
    return (x,y,x,y)

def window(*actions,new=False):
    image=root/"frame.png"
    image.unlink(missing_ok=True)
    args=[sys.argv[1],"--snapshot",image]
    args+=["--form",form] if new else [project]
    for a in actions:
        args+=["--drag",*map(str,a)]
    result=subprocess.run(args,timeout=210,capture_output=True,env=dict(os.environ,SLINT_SCALE_FACTOR="1"))
    print(result.stdout.splitlines()[:4],result.stderr[-500:])
    assert result.returncode==0 and b"dialog=0" in result.stdout
    return result.stdout

def config():
    return json.loads((project/"project.json").read_bytes())

with tempfile.TemporaryDirectory() as td:
    root=Path(td)
    photos=root/"фото"
    create(photos)
    project=root/"Обход"
    form=root/"form.json"
    form.write_text(json.dumps(dict(photos=photos,masks=photos,target=project,table=True),default=str))
    menu=click(20,12)
    model=click(234,13)
    save=click(70,101)
    apply=click(840,549)
    window(menu,click(70,46),apply,apply,new=True)
    shutil.rmtree(photos)
    play=click(612,48)
    assert b"goal=1 completed=1" in window(play)
    assert config()["runs"][0]["stage"]==1 and not config()["layers"]
    assert b"registered=24 pairs=48" in window(click(380,85),play)
    before=config()
    assert before["runs"][0]["stage"]==2
    assert b"goal=3 completed=3" in window(click(640,85),play)
    dense=config()
    assert len(dense["runs"])==1 and dense["runs"][0]["stage"]==3
    assert before["archives"]["matches"]==dense["archives"]["matches"]
    window(click(85,170),click(375,48),(745,322,795,372),click(474,48),menu,save)
    assert config()["layers"][1]["erased"]
    project=project.rename(root/"Перенос")
    assert b"goal=4 completed=4" in window(click(85,170),click(900,85),play)
    surface=config()["runs"][-1]
    assert surface["stage"]==4 and len(config()["layers"])==3
    assert b"goal=1 completed=4" in window()
    assert b"completed=3" in window(click(85,170),click(507,48))
    assert b"goal=5 completed=5" in window(click(1150,85),play)
    data=config()
    assert data["runs"][-1]["id"]==surface["id"]
    assert data["runs"][-1]["status"]=="done" and data["runs"][-1]["source"]==dense["layers"][1]["id"]
    archive=data["archives"]["models"]
    with zipfile.ZipFile(project/"cache"/archive["file"]) as z:
        assert z.testzip() is None
        item=next(v for k,v in archive["files"].items() if k.endswith("mesh.json"))
        assert json.loads(z.read(item["key"]+"/0"))["excluded"]>0
    glb=click(80,220)
    window(glb,click(342,48),(710,242,830,287),model,click(290,185),model,click(290,241),menu,save)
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
