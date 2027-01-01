"""Reader of .uow projects: UOW, version 1, CRC32, MessagePack; files in cache/*.zip. Requires msgpack."""
import atexit
from pathlib import Path
import shutil
import tempfile
import zipfile
import zlib
import msgpack

def read_uow(path):
    blob=Path(path).read_bytes()
    assert blob[:4]==b"UOW\x01"
    assert int.from_bytes(blob[4:8],"little")==zlib.crc32(blob[8:])
    return msgpack.unpackb(blob[8:],raw=False)

def project_file(path):
    """The .uow file itself or the only one in a folder."""
    path=Path(path)
    if path.is_file(): return path
    file,=[p for p in path.iterdir() if p.suffix.lower()==".uow"]
    return file

def contents(path,archive,entry):
    with zipfile.ZipFile(Path(path).parent/"cache"/archive["file"]) as z:
        return b"".join(z.read(f"{entry['key']}/{i}") for i in range(-(-entry["size"]//(8*1024*1024))))

def read_project(path):
    """List of photographs. They are unpacked until the end of the program, paths are absolute."""
    path=project_file(path)
    doc=read_uow(path)
    folder=Path(tempfile.mkdtemp(prefix="uow-"))
    atexit.register(shutil.rmtree,folder,True)
    for group in ("images","masks"):
        archive=doc["archives"].get(group)
        for name,entry in archive["files"].items() if archive else ():
            target=folder/name
            target.parent.mkdir(parents=True,exist_ok=True)
            target.write_bytes(contents(path,archive,entry))
    for view in doc["input"]["views"]:
        for field in ("photo","mask"):
            if field in view: view[field]=str(folder/view[field])
    return doc["input"]
