"""Opt-in, read-only check of local photos. All outputs go into a temporary tree."""
import csv
import json
import subprocess
import sys
import tempfile
from pathlib import Path

from PIL import Image, ImageChops

exe = Path(sys.argv[1]).resolve()
samples = Path(__file__).resolve().parents[1] / "samples"

with tempfile.TemporaryDirectory() as temp:
    root = Path(temp)
    for name, count in (("shurik", 97), ("shtangel", 20), ("nivaref", 24)):
        folder = root / name
        subprocess.run([exe, "import", samples / name, folder], check=True)
        views = json.loads((folder / "project.json").read_bytes())["views"]
        assert len(views) == count
        assert all("mask" not in v and v["photo"].lower().endswith(".jpg") for v in views)
        for v in views:
            with Image.open(folder / v["photo"]) as source:
                exif = source.getexif()
                details = exif.get_ifd(34665)
                m = v["metadata"]
                assert m["model"] == exif[272] and m["make"] == exif[271]
                assert m["orientation"] == exif.get(274, 1)
                assert m["lens"] == details[42036] and m["captured"] == details[36867]
                assert m["focal_mm"] == float(details[37386])
                assert m["equivalent_35mm"] == details[41989]
                assert m["digital_zoom"] == float(details[41988])

    folder = root / "active"
    subprocess.run([exe, "import", samples / "shurik", folder, "--use-masks"], check=True)
    views = json.loads((folder / "project.json").read_bytes())["views"]
    assert len({v["mask"] for v in views}) == len(views) == 97
    for v in views:
        assert Path(v["mask"]).stem == Path(v["photo"]).stem + "_msk"
        assert (v["width"], v["height"]) == (4096, 3072)
    for index in (1, 49, 97):
        output = root / f"view-{index}.png"
        subprocess.run([exe, "preview", folder, str(index), output], check=True)
        with Image.open(folder / views[index-1]["mask"]) as mask, Image.open(output) as image:
            assert image.size == mask.size
            assert ImageChops.difference(mask, image.getchannel("A")).getbbox() is None

    # Compare feature-center coordinates against the full-resolution user masks.
    matched = root / "matched"
    subprocess.run([exe, "match", folder, "1", "2", matched, "--use-masks"], check=True)
    with (matched / "matches.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert sum(r["f_inlier"] == "1" for r in rows) >= 12
    for number, view in enumerate(views[:2], 1):
        with Image.open(folder / view["mask"]) as mask:
            for r in rows:
                x = int(float(r[f"x{number}"]) + 0.5)
                y = int(float(r[f"y{number}"]) + 0.5)
                assert mask.getpixel((x, y)) >= 128

    # Keep the original paths relative to the same project directory.
    manifest = folder / "project.json"
    subset = json.loads(manifest.read_bytes())
    subset["views"] = views[48:52]
    manifest.write_text(json.dumps(subset), encoding="utf8")
    series, sparse = root / "series", root / "sparse"
    subprocess.run([exe, "match-series", folder, series, "--all", "--use-masks"], check=True)
    subprocess.run([exe, "align", folder, series, sparse], check=True)
    report = json.loads((sparse / "cameras.json").read_bytes())
    assert sum(c["registered"] for c in report["cameras"]) >= 3
    assert report["points"] >= 200 and report["median_error_px"] < 2

    # The strongest pair alone used to leave this series at three cameras.
    project, series, sparse = root / "nivaref", root / "full", root / "refined"
    subprocess.run([exe, "match-series", project, series, "--all", "--thorough"], check=True)
    subprocess.run([exe, "align", project, series, sparse, "--refine-focal"], check=True)
    report = json.loads((sparse / "cameras.json").read_bytes())
    assert sum(c["registered"] for c in report["cameras"]) >= 20
    assert report["points"] >= 1500 and report["median_error_px"] < 1.5
    assert 0.9 <= report["focal_scale"] <= 1.1
    for camera in report["cameras"]:
        expected = (4096**2 + 3072**2)**0.5 * 24 / (36**2 + 24**2)**0.5
        assert abs(camera["fx"] - expected * report["focal_scale"]) < 1e-6
