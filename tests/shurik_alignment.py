"""Regression for opposite sides of the masked drill. Requires cached thorough matches."""
import csv
import json
import math
import subprocess
import sys
from pathlib import Path

exe, project, matches, output = map(Path, sys.argv[1:])
subprocess.run([exe.resolve(), "align", project, matches, output,
                "--refine-focal", "--guide-masks"], check=True)
report = json.loads((output / "cameras.json").read_bytes())
views = report["cameras"]
assert len(views) == 97 and all(c["registered"] for c in views)
assert report["mask_guided"] and "excluded_pairs" not in report
assert report["points"] >= 14000 and report["mask_warnings"] == 0
fraction = sum(c["outside_mask"] for c in views) / sum(c["projected_points"] for c in views)
assert fraction < 0.04, fraction


def angle(a, b):
    # Third row of each world-to-camera rotation is the viewing direction.
    x, y = (views[i - 1]["R"][6:] for i in (a, b))
    dot = sum(u * v for u, v in zip(x, y))
    return math.degrees(math.acos(max(-1., min(1., dot))))


for pair in [(2, 9), (17, 10), (37, 76), (46, 79)]:
    assert angle(*pair) > 100, (pair, angle(*pair))
for pair in [(4, 5), (14, 15), (30, 31)]:
    assert angle(*pair) < 40, (pair, angle(*pair))
with (output / "rejected-pairs.csv").open() as file:
    rejected = {(int(r["frame1"]), int(r["frame2"])) for r in csv.DictReader(file)}
assert len(rejected) == report["rejected_pairs"]
assert {(2, 9), (37, 76)} <= rejected
print(f"Outside silhouettes: {fraction:.2%}, angle 2/9: {angle(2, 9):.1f} degrees")
