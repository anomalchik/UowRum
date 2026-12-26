"""Measure Windows peak working set when opening an existing schema 2 series."""
import argparse
import ctypes
import json
from pathlib import Path
import subprocess
import tempfile
import time

class Counters(ctypes.Structure):
    _fields_=[("size",ctypes.c_uint32),("faults",ctypes.c_uint32),
              ("peak",ctypes.c_size_t),("current",ctypes.c_size_t),
              ("quota",ctypes.c_size_t*4),("commit",ctypes.c_size_t),("max_commit",ctypes.c_size_t)]

parser=argparse.ArgumentParser()
parser.add_argument("exe",type=Path)
parser.add_argument("project",type=Path)
parser.add_argument("--frames",type=int,default=200)
args=parser.parse_args()
doc=json.loads((args.project/"project.json").read_bytes())
assert doc["schema"]==2 and args.frames>0
views=doc["views"]
for view in views:
    for key in ("photo","mask"):
        if key in view:
            view[key]=str((args.project/view[key]).resolve())
doc["views"]=[views[i%len(views)] for i in range(args.frames)]
with tempfile.TemporaryDirectory() as td:
    root=Path(td)
    (root/"project.json").write_text(json.dumps(doc))
    t=time.monotonic()
    with subprocess.Popen([args.exe,root,"--snapshot",root/"frame.png"],stdout=subprocess.PIPE) as p:
        output=p.communicate(timeout=600)[0]
        assert p.returncode==0 and f"checked={args.frames} ".encode() in output
        mem=Counters()
        mem.size=ctypes.sizeof(mem)
        if not ctypes.windll.psapi.GetProcessMemoryInfo(ctypes.c_void_p(int(p._handle)),ctypes.byref(mem),mem.size):
            raise ctypes.WinError()
        print(json.dumps(dict(seconds=time.monotonic()-t,series=len(views),frames=args.frames,
                              peak_ws=mem.peak,peak_commit=mem.max_commit)))
