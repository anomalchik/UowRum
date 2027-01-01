# Refining calibration after alignment

The experimental `calibrate` command is meant for photos taken with one lens at the same resolution. It reads `cameras.json`, `tracks.csv` and `sparse.ply` from the `align` result. The source project must contain the photos and active masks. Choose a new directory with enough space for PNG copies of all frames.

```powershell
& $ur calibrate out/example out/guided out/calibrated
& $ur dense out/calibrated out/calibrated out/cal-dense --use-masks --patchmatch --detail
& $ur refine-series out/calibrated out/calibrated out/cal-dense out/cal-refined --use-masks
& $ur mesh out/calibrated out/calibrated out/cal-dense out/cal-mesh --refined out/cal-refined --adaptive
```

For a project without masks remove `--use-masks` from both commands. The new directory holds a `.uow` project with corrected photos and masks in `cache/`, refined camera poses and parameters in `cameras.json`, transformed observation coordinates in `tracks.csv` and updated points in `sparse.ply`. Project metadata keeps the details of the original capture. Depth is computed with the refined parameters from `cameras.json`. Calibrating this result again is not allowed. Old depth maps do not fit the corrected photos.

## Model

Joint optimisation refines point coordinates, camera poses, a common focal length factor and individual corrections per frame. The pose of the first camera of the starting pair is fixed. A Huber loss with a threshold of 2 pixels is used. The logarithms of the common factor and of the individual corrections have prior standard deviations of 0.05 and 0.01 for a noise of one pixel. The corrections are limited to 0.1 and 0.075 in absolute value. The scene scale stays arbitrary; comparing two clouds may require a similarity transform.

In normalised coordinates `(x,y)` the radial distortion factor is `1 + k1*r² + k2*r⁴`, where `r² = x² + y²`. The coefficients are shared by the series. The transform is checked to be monotonic up to the image corners. The principal point is fixed, tangential distortion is not estimated. The photo and the mask go through the same inverse mapping with bilinear interpolation in original coordinates before EXIF rotation. Pixels outside the frame are black.

`cameras.json` contains a `calibration` section with the coefficients, focal corrections, the number of accepted steps and the objective values. `median_raw_error_px` and `p95_raw_error_px` are measured in original pixels over the observations used in the optimisation. To project onto the corrected PNG files use the ordinary pinhole model without applying the coefficients again.

## Limitations

At least five cameras with twenty observations each are required. Limits: 500 frames, 32 MP per frame, up to a million points. These are safety limits; memory use also depends on the number of observations. Weak overlap, uniform viewpoints, mixed lenses and wrong matches can give incorrect parameters even when the track error goes down. The individual focal correction can compensate for other model errors. Check the silhouettes and the geometry of the result.
