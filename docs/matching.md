# Checking UowRum matching

Conditions: Windows amd64, RTX 3060, OpenCV 4.12.0, SIFT with precise pyramid upscaling, at most 3000 features, long side up to 1600 pixels. The `shurik` series: 97 JPEG files and 97 finished PNG masks. Repeated orientations of one feature are removed before the geometry is estimated.

```powershell
$ur = ".\build\windows\uowrum.exe"
& $ur import samples/shurik out/repro --use-masks
& $ur match-series out/repro out/window-original --window 5
& $ur match-series out/repro out/window-masked --window 5 --use-masks
& $ur match-series out/repro out/all-masked --all --use-masks
```

| Mode | Candidates | EPIPOLAR_SUPPORT | PLANAR_OR_ROTATION | INSUFFICIENT_SUPPORT | Components |
|---|---:|---:|---:|---:|---:|
| Window 5 without masks | 470 | 299 | 1 | 170 | 6 |
| Window 5 with masks | 470 | 248 | 4 | 218 | 7 |
| All pairs with masks | 4656 | 1153 | 20 | 3483 | 1 |

The graph vertices are all frames, the edges are only the `pairs.csv` rows with the status `EPIPOLAR_SUPPORT`. In the full search the results of the first 470 pairs matched the windowed pass with masks. Frames 11 and 86, for example, gave 295 matches by F. If at least 30 matches by F are also required for every link, even the full graph falls apart into groups of 94, 2 and 1 frame. Weak links need to be checked by tracks and pose estimation.

To measure the influence of the background separately from the number of edges, all `observations.csv` rows with `f_inlier=1` were taken, including pairs with warnings. Both points were rounded to original pixels and checked against the PNG masks. For window 5, 25,800 of 40,382 such matches lie inside the object without filtering and 26,910 of 26,910 with filtering. For frames 1 and 2 it is 195 of 524 and 209 of 209. This is the number of observation pairs; one physical point may occur in many pairs. Masks define the checked area, not whether a match is true.

Conclusion for the next stage: keep the local search, add a search for distant viewpoints and a check of links between components. Connectivity alone does not confirm correct poses or accurate geometry.

## Restarting and refining the focal length

```powershell
& $ur import samples/nivaref out/niva
& $ur match-series out/niva out/niva-detail --all --thorough
& $ur align out/niva out/niva-detail out/fixed
& $ur align out/niva out/niva-detail out/refined --refine-focal
```

On `nivaref`, out of 276 pairs the standard processing gave 47 pairs supported by F and the extended one 84. The first starting pair of the extended mode (15, 16) gave only three cameras. The restart (10, 11) gave 23 of 24 cameras and 2302 points with the same PnP thresholds. For frame 24 only the pairs with frames 1 and 2 were supported by F. In the standard mode the restart raised coverage from 6 to 8 cameras.

Comparison of `align` on the same input CSV files without refinement and with `--refine-focal`. The initial focal length is 2840.07 pixels. Errors are in original pixels after filtering.

| Series and matching mode | Cameras | Refined f | Median before → after | P95 before → after | Points before → after |
|---|---:|---:|---:|---:|---:|
| nivaref, `--thorough` | 23/24 | 2831.99 | 0.815 → 0.817 | 2.511 → 2.467 | 2302 → 2302 |
| shtangel, standard | 20/20 | 2918.37 | 1.055 → 1.009 | 3.543 → 3.251 | 2130 → 2127 |
| shurik, standard with masks | 93/97 | 2952.47 | 1.037 → 0.984 | 3.508 → 3.254 | 9429 → 9421 |
| shurik, `--thorough` with masks | 97/97 | 2955.69 | 1.135 → 1.058 | 3.786 → 3.427 | 15064 → 15053 |

The estimates differ for one phone. Without an independent calibration it is impossible to say which is closer to the physical focal length. On a synthetic scene a test checks that the known focal length is recovered within 1% from an initial error of 5%.

## Opposite sides merged on shurik

Both `shurik` reconstructions in the table above wrongly merged the sides of the object. With `--thorough --refine-focal` the angle between the optical axes of frames 2 and 9 was about 2°, although the chuck faces different ways in the photos. The pair 37 and 76 had 109 matches by F, concentrated on the battery. Checking only the track observations did not reveal the problem: all 51,608 observations were inside the masks.

For a control reconstruction the viewpoints were split by sides by hand, the links through the ends were kept and 471 of 1606 pairs supported by F were excluded. `align` parameters: `--refine-focal --check-masks --exclude-pairs out/shurik-excluded.csv`. The exclusion list is tied to the local series and its frame order.

| Measure | Original model | After excluding pairs |
|---|---:|---:|
| Cameras | 97 | 97 |
| Angle between the axes of frames 2 and 9 | 2° | 117° |
| Points | 15,053 | 15,510 |
| Median observation error, px | 1.058 | 1.047 |
| Share of whole-cloud projections outside the silhouette | 14.25% | 2.22% |
| Frames with a share above 10% | 78 | 0 |

### Automatic pose check by silhouettes

```powershell
& $ur match-series out/repro out/detail --all --thorough --use-masks
python tests/shurik_alignment.py $ur out/repro out/detail out/auto
```

A separate test runs `align --guide-masks --refine-focal` without manual exclusions. A 256 × 256 grid (64 KiB) is stored for every mask; a cell is occupied if it touches at least one object pixel. With at least 100 projections in a frame, up to 6% may fall on the background. After optimisation the skipped cameras are checked once more by points with three or more observations and a tolerance of 10%. If there are not enough such projections, the initial check is used.

With coverage of 80% or more, ray intersections are checked with the poses found. If less than a quarter of the matches of a pair agree with the poses, the pair is excluded when tracks are rebuilt. Nearly parallel rays of the same direction are considered acceptable. If a camera is left with fewer than 10 observations after the rebuild, or the model fails the second silhouette check, the previous model is kept. The final statistics use full-size masks.

On `shurik` this gave 97/97 cameras, 15,900 points, 2.11% of projections outside the masks and an angle of 116.8° between frames 2 and 9. Of the 561 automatically excluded pairs 466 were in the manual list. After aligning the coordinate systems the median difference of camera orientations from the manual reconstruction was 0.26°, the maximum 1.40°. This compares two estimates of one scene. There is no independent pose ground truth. On standard matches without `--thorough` only 72/97 cameras were registered in the experiment.
