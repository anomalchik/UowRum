"""Measure representative ZIP operations without changing the source files."""
import argparse
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter
from zipfile import ZipFile, ZIP_STORED, ZIP_DEFLATED
import tracemalloc

parser=argparse.ArgumentParser()
parser.add_argument("files",nargs="+",type=Path)
parser.add_argument("--large",action="store_true")
args=parser.parse_args()
block=8*1024**2
with TemporaryDirectory() as tmp:
    for file in args.files:
        data=file.open("rb").read(block)
        for method in [ZIP_STORED,ZIP_DEFLATED]:
            path=Path(tmp)/"measure.zip"
            tracemalloc.start()
            with ZipFile(path,"w",method,compresslevel=1) as z:
                z.writestr("a",data)
            start=perf_counter()
            with ZipFile(path,"a",method,compresslevel=1) as z:
                z.writestr("b",data)
            mid=perf_counter()
            with ZipFile(path) as z:
                assert z.read("b")==data
                size=z.getinfo("b").compress_size
            print(file.name,method,len(data),size,"ms",round(1000*(mid-start),2),
                  round(1000*(perf_counter()-mid),2),"peak",tracemalloc.get_traced_memory()[1])
            tracemalloc.stop()
    if args.large:
        path=Path(tmp)/"large.zip"
        with ZipFile(path,"w") as z:
            for i in range(513):
                z.writestr(str(i),bytes(block))
            z.writestr("end",b"done")
        with ZipFile(path) as z:
            assert z.getinfo("end").header_offset>2**32 and z.read("end")==b"done"
            print("ZIP64",path.stat().st_size)
