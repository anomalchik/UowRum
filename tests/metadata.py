"""JPEG metadata, including malformed APP1, and an independent EXIF orientation oracle."""
import json
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

from PIL import Image, ImageOps

exe = Path(sys.argv[1]).resolve()


def exif(order, tag, denominator=100):
    def pack(fmt, *args):
        return struct.pack(order + fmt, *args)

    # Three main IFD entries and two EXIF entries; little and big endian.
    header = (b"II" if order == "<" else b"MM") + pack("HI", 42, 8)
    main = (pack("H", 3) + pack("HHI4s", 272, 2, 4, b"Cam\0") +
            pack("HHIHxx", 274, 3, 1, tag) + pack("HHII", 34665, 4, 1, 50) + bytes(4))
    sub = (pack("H", 2) + pack("HHII", 37386, 5, 1, 80) +
           pack("HHIHxx", 41989, 3, 1, 24) + bytes(4))
    return b"Exif\0\0" + header + main + sub + pack("II", 559, denominator)


with tempfile.TemporaryDirectory() as temp:
    root = Path(temp)
    photos = root / "images"
    photos.mkdir()
    project = root / "project"
    image = Image.new("RGB", (15, 9))
    image.putdata([(i, 255-i, 128) for i in range(135)])
    mask = Image.new("L", image.size)
    mask.putdata(list(range(135)))
    for tag in range(1, 9):
        image.save(photos / f"{tag}.jpg", exif=exif("<" if tag % 2 else ">", tag))
        mask.save(photos / f"{tag}_msk.png")
    if sys.argv[2] == "metadata":
        image.save(photos / "9.jpg", exif=exif("<", 1, 0))
        image.save(photos / "a.jpg", exif=b"Exif\0\0II*\0\xff\xff\xff\xff")
        image.save(photos / "b.jpg", exif=exif(">", 9))
        result = subprocess.run([exe, "import", photos, project], capture_output=True, check=True)
        assert b"Truncated EXIF" in result.stderr and b"Invalid EXIF orientation" in result.stderr
        views = json.loads((project / "project.json").read_bytes())["views"]
        for tag, view in enumerate(views[:8], 1):
            m = view["metadata"]
            assert m["orientation"] == tag and m["model"] == "Cam"
            assert m["equivalent_35mm"] == 24 and m["focal_mm"] == 5.59
        assert "focal_mm" not in views[8]["metadata"]
        assert all(v["metadata"]["orientation"] == 1 for v in views[9:])
    else:
        subprocess.run([exe, "import", photos, project, "--use-masks"], check=True)
        for tag in range(1, 9):
            output = root / f"{tag}.png"
            subprocess.run([exe, "preview", project, str(tag), output], check=True)
            expected = mask.copy()
            expected.getexif()[274] = tag
            expected = ImageOps.exif_transpose(expected)
            with Image.open(output) as preview:
                assert preview.size == expected.size
                assert preview.getchannel("A").tobytes() == expected.tobytes(), tag
