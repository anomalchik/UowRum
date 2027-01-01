"""Neural masks on real photos against supplied masks. Skipped without the model."""
from pathlib import Path
import shutil
import statistics
import subprocess
import sys
import tempfile
import time
import numpy as np
from PIL import Image

root=Path(__file__).resolve().parents[1]
model=root/".tools/keep/isnet-general-use.uwm"
if not model.exists():
    sys.exit(77)
with tempfile.TemporaryDirectory() as td:
    temp=Path(td)
    photos=temp/"photos"
    photos.mkdir()
    files=sorted((root/"samples/shurik").glob("*.jpg"))[::12]
    for f in files:
        shutil.copy(f,photos)
    subprocess.run([sys.argv[1],"import",photos,temp/"input"],check=True,stdout=subprocess.DEVNULL)
    start=time.perf_counter()
    subprocess.run([sys.argv[1],"segment",temp/"input",temp/"masks",model],check=True)
    seconds=time.perf_counter()-start
    scores=[]
    for i,f in enumerate(files):
        mask=np.asarray(Image.open(temp/f"masks/mask-{i+1}.png"))>127
        truth=np.asarray(Image.open(f.with_name(f.stem+"_msk.png")).convert("L"))>127
        assert mask.shape==truth.shape
        scores.append((mask&truth).sum()/(mask|truth).sum())
    print("IoU",[round(s,3) for s in scores],f"{seconds:.1f} s")
    assert statistics.median(scores)>.93 and min(scores)>.7
