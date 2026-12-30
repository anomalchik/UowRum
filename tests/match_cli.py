"""SIFT + Vulkan + geometric verification on a known planar translation."""
import csv
import random
import subprocess
import sys
import tempfile
from pathlib import Path

from PIL import Image, ImageDraw

exe = Path(sys.argv[1]).resolve()


def run(*args, ok=True):
    result = subprocess.run([exe, *map(str, args)], capture_output=True)
    if (result.returncode == 0) != ok:
        raise AssertionError((args, result.stdout, result.stderr))
    return result.stdout.decode("utf8")


with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    images = root / "images"
    images.mkdir()
    rng = random.Random(7)
    a = Image.new("RGB", (640, 480), "white")
    draw = ImageDraw.Draw(a)
    for _ in range(500):
        x, y = rng.randrange(580), rng.randrange(440)
        draw.rectangle((x, y, x+rng.randrange(4, 22), y+rng.randrange(4, 22)),
                       fill=tuple(rng.randrange(215) for _ in range(3)))
    mask = Image.new("L", a.size)
    ImageDraw.Draw(mask).rectangle((60, 60, 310, 370), fill=255)
    for i, (x, y) in enumerate(((0, 0), (26, 14)), 1):
        photo = Image.new("RGB", a.size, "white")
        photo.paste(a, (x, y))
        photo.save(images / f"{i}.png")
        region = Image.new("L", a.size)
        region.paste(mask, (x, y))
        region.save(images / f"{i}_msk.png")
    Image.new("RGB", a.size).save(images / "3.png")
    Image.new("L", a.size).save(images / "3_msk.png")
    project = root / "project"
    run("import", images, project, "--use-masks")
    out = root / "translated"
    report = run("match", project, 1, 2, out, "--use-masks")
    assert "PLANAR_OR_ROTATION" in report, report
    with (out / "matches.csv").open() as f:
        matches = list(csv.DictReader(f))
    for side in ("1", "2"):
        coordinates = {(int(float(m["x"+side])+0.5),int(float(m["y"+side])+0.5)) for m in matches}
        assert len(coordinates) == len(matches)
    accurate = 0
    for m in matches:
        x, y, u, v = (float(m[k]) for k in ("x1", "y1", "x2", "y2"))
        assert 59.5 <= x < 310.5 and 59.5 <= y < 370.5
        assert 85.5 <= u < 336.5 and 73.5 <= v < 384.5
        if m["h_inlier"] == "1" and abs(u-x-26) < 1 and abs(v-y-14) < 1:
            accurate += 1
    assert accurate > 40 and accurate >= 0.9 * len(matches), (accurate, len(matches))
    with Image.open(out / "matches.png") as vis:
        assert vis.size == (1292, 480)
    run("match", project, 1, 1, root / "same", ok=False)
    run("match", project, 1, 2, out, ok=False)
    run("match", project, 1, 4, root / "invalid", ok=False)
    assert "INSUFFICIENT_SUPPORT" in run("match", project, 1, 3, root / "empty", "--use-masks")
    series = root / "series"
    summary = run("match-series", project, series, "--window", 1, "--use-masks")
    assert "Pairs: 2" in summary and "Insufficient support: 1" in summary
    with (series / "pairs.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert [r["status"] for r in rows] == ["PLANAR_OR_ROTATION", "INSUFFICIENT_SUPPORT"]
    with (series / "observations.csv").open() as f:
        accepted = list(csv.DictReader(f))
    assert accepted == [m for m in matches if m["h_inlier"] == "1" or m["f_inlier"] == "1"]
    thorough = root / "thorough"
    run("match-series", project, thorough, "--window", 1, "--use-masks", "--thorough")
    with (thorough / "pairs.csv").open() as f:
        detailed = list(csv.DictReader(f))
    assert int(detailed[0]["h_inliers"]) > 40 and int(detailed[1]["mutual"]) == 0
    run("match-series", project, root / "limited", "--window", 1, "--use-masks", "--thorough", "--side", 400, "--features", 200)
    with (root / "limited/pairs.csv").open() as f:
        limited = list(csv.DictReader(f))
    assert 0 < int(limited[0]["features1"]) <= 200 < int(detailed[0]["features1"])
    unmasked = root / "unmasked"
    run("import", images, unmasked)
    run("match", unmasked, 1, 2, root / "missing", "--use-masks", ok=False)
