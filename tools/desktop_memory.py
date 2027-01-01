"""Measure Windows peak working set opening a .uow."""
import argparse
import ctypes
import json
import re
from pathlib import Path
import subprocess
import tempfile
import time
import msgpack

class Counters(ctypes.Structure):
    _fields_=[("size",ctypes.c_uint32),("faults",ctypes.c_uint32),
              ("peak",ctypes.c_size_t),("current",ctypes.c_size_t),
              ("quota",ctypes.c_size_t*4),("commit",ctypes.c_size_t),("max_commit",ctypes.c_size_t)]

parser=argparse.ArgumentParser()
parser.add_argument("exe",type=Path)
parser.add_argument("project",type=Path)
args=parser.parse_args()
with tempfile.TemporaryDirectory() as td:
    root=Path(td)
    target=args.project
    frames=len(msgpack.unpackb(target.read_bytes()[8:])["input"]["views"])
    t=time.monotonic()
    with subprocess.Popen([args.exe,target,"--snapshot",root/"frame.png"],stdout=subprocess.PIPE) as p:
        output=p.communicate(timeout=600)[0]
        assert p.returncode==0 and f"checked={frames} ".encode() in output
        progress=list(map(int,re.findall(rb"opening=(\d+)",output)))
        assert progress==sorted(progress)
        mem=Counters()
        mem.size=ctypes.sizeof(mem)
        if not ctypes.windll.psapi.GetProcessMemoryInfo(ctypes.c_void_p(int(p._handle)),ctypes.byref(mem),mem.size):
            raise ctypes.WinError()
        print(json.dumps(dict(seconds=time.monotonic()-t,frames=frames,opening_ticks=len(progress),
                              opening_percent=sorted(set(progress)),
                              peak_ws=mem.peak,peak_commit=mem.max_commit)))
