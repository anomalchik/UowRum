"""Join ncnn param and bin files: magic UWN1, little-endian param size, param, NUL, weights."""
from hashlib import sha256
from pathlib import Path
import sys

param,weights,target=map(Path,sys.argv[1:4])
graph=param.read_bytes().replace(b"\r\n",b"\n")+b"\0"
data=b"UWN1"+len(graph).to_bytes(4,"little")+graph+weights.read_bytes()
target.write_bytes(data)
print(target,len(data),sha256(data).hexdigest())
