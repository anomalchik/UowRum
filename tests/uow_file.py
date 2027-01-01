"""Independent writer of the desktop project format; the reader is tools/uow.py."""
import json
from pathlib import Path
import sys
import time
import zipfile
import zlib
import msgpack
sys.path.append(str(Path(__file__).resolve().parents[1]/"tools"))
from uow import contents,project_file,read_project,read_uow

def message(key,*values):
    """Text of the Russian interface as the window prints it."""
    strings=Path(__file__).resolve().parents[1]/"res/strings/ru.json"
    return json.loads(strings.read_text(encoding="utf-8"))[key].format(*values).encode()

def write_uow(path,document):
    body=msgpack.packb(document,use_bin_type=True)
    path.write_bytes(b"UOW\x01"+zlib.crc32(body).to_bytes(4,"little")+body)

def make_uow(path,views,run=None,layers=(),stage=1,mode="object",schema=2):
    """Pack photos lying next to PATH and the files of one finished run: {"poses/cameras.json": bytes}."""
    groups={}
    def add(group,key,data):
        groups.setdefault(group,{})[key]=data
        return key
    rows=[]
    for i,view in enumerate(views):
        row=dict(view,id=i)
        for field,group in (("photo","images"),("mask","masks")):
            if field in view:
                row[field]=add(group,f"{group}/{i}/{Path(view[field]).name}",(path.parent/view[field]).read_bytes())
        rows.append(row)
    for name,data in (run or {}).items():
        file=Path(name).name
        group={"cameras.json":"cameras","sparse.ply":"sparse"}.get(file,"dense" if file.startswith("dense.") else "depth")
        add(group,"run-1/"+name,data)
    (path.parent/"cache").mkdir(exist_ok=True)
    stamp=time.time_ns()
    archives={}
    for group,files in groups.items():
        name=f"{group}-{stamp}.zip"
        entries={}
        with zipfile.ZipFile(path.parent/"cache"/name,"w") as z:
            for n,(key,data) in enumerate(files.items()):
                for k in range(0,len(data),8*1024*1024): z.writestr(f"{n}/{k//(8*1024*1024)}",data[k:k+8*1024*1024])
                entries[key]=dict(key=str(n),size=len(data),crc=zlib.crc32(data))
        archives[group]=dict(file=name,files=entries,signatures={k:[len(d),133500000000000000] for k,d in files.items()})
    inputs=list(range(len(views)))
    runs=[dict(id="run-1",pipeline=2,stage=stage,inputs=inputs,revision=0,masks=False,status="checkpoint")] if run else []
    records=[dict(id=str(n+1),file="run-1/"+file,count=count,
                  **(dict(poses="run-1/poses",dense="run-1/dense",inputs=inputs) if file.startswith("dense/") else {}))
             for n,(file,count) in enumerate(layers)]
    write_uow(path,dict(schema=3,input=dict(schema=schema,mode=mode,views=rows),disabled=[False]*len(views),
                        revision=0,runs=runs,layers=records,archives=archives))
    return path

def stored(path,name):
    """Contents of the last archived file with this ending."""
    archive,entry=[(a,e) for a in read_uow(path)["archives"].values() for k,e in a["files"].items() if k.endswith(name)][-1]
    return contents(path,archive,entry)

def write_project(folder,doc):
    """Pack the photographs as they are now into the project of a folder."""
    folder=Path(folder)
    found=[p for p in folder.iterdir() if p.suffix==".uow"]
    return make_uow(found[0] if found else folder/"project.uow",doc["views"],mode=doc["mode"],schema=doc["schema"])
