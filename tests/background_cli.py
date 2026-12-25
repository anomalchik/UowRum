import json
import subprocess
import sys
import tempfile
from pathlib import Path
import numpy as np
from PIL import Image

with tempfile.TemporaryDirectory() as tmp:
    root=Path(tmp)
    rng=np.random.default_rng(145)
    bg=rng.integers(40,180,(160,240,3),dtype=np.uint8)
    Image.fromarray(bg).save(root/"empty.png")
    y,x=np.indices(bg.shape[:2])
    obj=(x-120)**2+(y-80)**2<48**2
    axis=(x-120)**2+(y-80)**2<10**2
    views=[]
    for i in range(9):
        photo=bg.copy()
        photo[obj]=230 if i%2 else 10
        photo[axis]=225
        image=np.roll(photo,i%5-2,axis=1)+i
        name=f"{i}.png"
        Image.fromarray(image).save(root/name)
        views.append(dict(photo=name,width=240,height=160,metadata=dict(orientation=1)))
    (root/"project.json").write_text(json.dumps(dict(schema=2,mode="turntable",views=views)))
    for tag,args in [("series",[]),("plate",["--empty",root/"empty.png"])]:
        dest=root/tag
        cmd=[sys.argv[1],"background",root,dest,*args]
        subprocess.run(cmd,check=True)
        assert subprocess.run(cmd,capture_output=True).returncode!=0
        data=json.loads((dest/"project/project.json").read_bytes())
        for i,v in enumerate(data["views"]):
            mask=np.asarray(Image.open(dest/"project"/v["mask"]))>0
            truth=np.roll(obj,i%5-2,axis=1)
            assert (mask&truth).sum()/(mask|truth).sum()>.90
            if not args:
                assert Image.open(dest/f"uncertain-{i+1}.png").getpixel((120,80))==255
    assert np.array_equal(np.asarray(Image.open(root/"empty.png")),bg)
