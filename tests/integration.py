"""Black-box CLI tests; generated fixtures only, no project photos required."""
import json
import struct
import subprocess
import sys
import tempfile
import zlib
from pathlib import Path

exe = Path(sys.argv[1]).resolve()


def run(*args, ok=True):
    proc = subprocess.run([exe, *args], capture_output=True)
    if (proc.returncode == 0) != ok:
        raise AssertionError((args, proc.returncode, proc.stdout, proc.stderr))
    return proc.stdout.decode("utf8").replace("\r\n", "\n")


def png(file, width, height):
    def chunk(tag, data):
        return (struct.pack(">I", len(data)) + tag + data +
                struct.pack(">I", zlib.crc32(tag + data)))
    file.write_bytes(
        b"\x89PNG\r\n\x1a\n" +
        chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0)) +
        chunk(b"IDAT", zlib.compress((bytes([0]) + b"\xff" * width) * height)) +
        chunk(b"IEND", b""))


with tempfile.TemporaryDirectory() as temp:
    root = Path(temp)
    photos, masks = root / "кадры 1", root / "маски"
    photos.mkdir()
    masks.mkdir()
    png(photos / "вид.01.png", 13, 11)
    png(photos / "вид.01_msk.png", 13, 11)
    png(photos / "вид.02.png", 13, 11)
    assert "Photos: 2\nMasks: 1" in run("scan", photos)
    dest = root / "проект"
    run("import", photos, dest, "--use-masks", ok=False)
    assert not dest.exists()
    run("import", photos, dest)
    manifest = dest / "project.json"
    original = manifest.read_bytes()
    assert all("mask" not in v for v in json.loads(original)["views"])
    run("import", photos, dest, ok=False)
    assert original == manifest.read_bytes()
    assert run("pairs", dest, "--loop").splitlines() == ["first,second,source", "1,2,sequence"]
    assert run("pairs", dest, "--all").splitlines()[-1] == "1,2,all"
    run("pairs", dest, "--window", "0", ok=False)
    run("pairs", dest, "--window", "3", "--all", ok=False)
    run("pairs", dest, "--all", "--loop", ok=False)
    doc = json.loads(original)
    assert doc["schema"] == 2
    assert "focal length in pixels unknown" in run("cameras", dest)
    doc["views"][0]["metadata"]["orientation"] = 65537
    manifest.write_text(json.dumps(doc), encoding="utf8")
    run("cameras", dest, ok=False)
    doc["schema"] = 1
    for v in doc["views"]:
        del v["metadata"]
    manifest.write_text(json.dumps(doc), encoding="utf8")
    assert "unknown camera" in run("cameras", dest)
    manifest.write_bytes(original)
    args = ["--masks-dir", masks, "--template", "mask_{stem}.png"]
    png(masks / "mask_вид.01.png", 13, 11)
    png(masks / "mask_вид.02.png", 11, 13)
    run("import", photos, root / "bad", *args, "--use-masks", ok=False)
    run("import", photos, root / "without-masks", *args)
    png(masks / "mask_вид.02.png", 13, 11)
    run("import", photos, root / "ok", *args, "--use-masks", "--mode", "turntable")
    data = json.loads((root / "ok/project.json").read_bytes())
    assert data["mode"] == "turntable" and len(data["views"]) == 2
    for v in data["views"]:
        assert (root / "ok" / v["mask"]).is_file()
        assert Path(v["mask"]).name == "mask_" + Path(v["photo"]).name
    run("preview", dest, "1", root / "out.png", ok=False)
    run("preview", root / "ok", "0", root / "out.png", ok=False)
