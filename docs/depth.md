# Depth maps and point fusion

## Computing a map

`sweepGpu` takes a `maxDispatchRows` limit (a multiple of 8, 64 by default). It limits the number of rows in one Vulkan submission. Neighbouring strips share the map buffer, so a submission border does not cut the window or the propagation of planes. This limits the duration of GPU work per submission; the whole map must still fit in memory. `depth_blocks` compares depths, scores and ambiguous peaks for limits of 8, 24 and 64 rows, including an incomplete last strip and occlusion.

1. In one pass over `tracks.csv` and `sparse.ply` the program collects the depths of visible points and estimates camera overlap. A reference frame needs at least 16 points. A neighbour needs at least 12 common points with an angle between rays of 2° to 35°. Angles of 10° to 15° get the highest weight. The three neighbours with the largest total weight are chosen.
2. Images are reduced to the working size of the reference frame (long side up to 640 pixels). Camera parameters are recomputed with pixel centres taken into account. With masks, pixels below 128 after scaling are excluded.
3. Vulkan checks 96 hypotheses uniform in inverse depth. The range comes from the depths of the reference frame after cutting about 2% from each end, and is widened by 10% each way. For every hypothesis a 5 × 5 window is transferred to the neighbours by the projective transform of a plane parallel to the image plane of the reference camera.
4. The score is the mean of the two best zero-mean normalised correlations (ZNCC). An inner maximum of at least 0.8 with a lead of 0.04 over the competing peak is required. The position of the maximum is refined by a parabola. Low-contrast areas and windows crossing the mask border are skipped. Afterwards at least 5 of 9 pixels, including the central one, must agree in depth within 2%.

The Vulkan buffer holds the transform parameters, four grey images and two output maps: `176 + 24 × width × height` bytes. Processing goes in strips of 32 rows. The full three-dimensional cost array is not stored.

### Dark areas (`--shadows`)

By default a window of 25 samples must have a brightness standard deviation of at least 4 in the reference frame and 3 in the neighbour (scale 0–255). In shadows this may reject visible texture of black rubber or plastic before the correlation is computed.

The `--shadows` flag of `depth` and `dense` lowers these thresholds to 1.6 and 1.2 for a mean window brightness up to 32. Between 32 and 96 the thresholds return smoothly to normal by `smoothstep`. Every window is checked by its own brightness. The rule applies to both levels of `--detail`, including slant refinement and PatchMatch. The flag is written to `depth.json` and `dense.json`.

The original samples for ZNCC, point RGB and masks are kept. Requirements for matching and for checks in other views stay the same. In a uniform area without texture a reliable measurement is still impossible. With strong noise or JPEG compression the extra matches may be wrong.

`refine-gaps`, `refine-series` and `refine-region` inherit `shadows` from the `depth.json` of each reference frame. For old maps without this field the mode is off. On originals the standard deviation threshold drops from 2 to 1.2 with the same dependence on mean brightness. The rule applies to the direct search and the reverse confirmation. The mode is written to `gaps.json` or `region.json`.

### Two resolution levels (`--detail`)

```powershell
& $ur depth out/example out/guided 36 out/detail-view36 --detail --use-masks
& $ur dense out/example out/guided out/detail-dense --detail --use-masks
```

The long side is limited to 1600 pixels. If it exceeds 640 pixels, a preliminary map with a long side of 640 is computed first. The second pass takes the nearest sample of the preliminary map as the initial estimate and checks 25 values with a step of a quarter of the base inverse depth interval. Without an estimate the whole range is checked with 191 hypotheses. At the second level brightness is smoothed by a Gaussian (σ = 1.25 pixels) and the 25 window samples are taken every 3 pixels. These settings keep the context as the image grows. The second map is computed in strips of 8 rows, the buffer takes `176 + 28 × width × height` bytes.

If only two neighbours are available, the score is the mean of their correlations. If only one neighbour passed the threshold of 12 common points, views with 6–11 points are added to the candidates. The consistency check between maps during fusion stays mandatory. A looser choice of neighbours may increase the number of wrong matches. Compare the modes by cross-sections and agreement with other views, not only by the number of points.

### Slanted planes (`--slanted`)

On a flat area inverse depth depends linearly on pixel coordinates. At the last resolution level the shader checks eight gradient directions every 45° with the modulus `1.35 / (Z × fx)`. This is a local refinement of one plane sweep peak. There is no propagation of hypotheses between pixels as in PatchMatch.

The original maximum must be in the range [0.55; 0.98) with a lead of at least 0.04 over the competing peak. A replacement needs a ZNCC gain of 0.02 in the central hypothesis and a local maximum relative to the two neighbouring depths with the same slant. The position is refined by a parabola. The common thresholds for accepting a depth and checking it against other maps are kept. If the original peak is missed, this method cannot recover the depth.

`tests/cylinder_cli.py` draws four views of a textured cylinder of radius 1 with known cameras. The nearest intersection of a ray with the cylinder is used for checking. The test measures the share of pixels with a Z error below 0.025 in the side strips (50–65 pixels from the axis), the median error of accepted measurements and the number of errors above 0.05. An artificial gap in the mask of the reference frame must stay empty.

### PatchMatch initialised by plane sweep (`--patchmatch`)

Plane sweep gives the initial depths. At the last resolution level Vulkan runs three PatchMatch iterations. A plane is stored as inverse depth at the window centre and its two derivatives in image coordinates. With `--slanted` the accepted slant is the initial one. The extra memory in the shared buffer is 8 bytes per working pixel.

1. Pixels are processed in checkerboard order. Each half-pass updates only one colour. The four nearest neighbours and four more at a distance of 5 pixels in the first iteration or 3 in the later ones belong to the other colour. A memory barrier separates shader runs. Propagation also works across the borders of 64-row strips.
2. For every neighbouring plane the inverse depth at the current pixel is computed. ZNCC similarity is recomputed on its own window. Six random proposals with a shrinking radius in depth and slant are added. If there is no plane, a random inverse depth from the original range is checked. The sequence is set by the pixel index and the half-pass number.
3. An improvement above 0.005 with ZNCC of at least 0.86 is kept. Original scores of 0.995 and above do not change. Low contrast, leaving the mask and window borders are handled as in the initial search. With `--guide-depth` the pairs passed to the CPU are excluded from propagation. The result goes through the local check and the usual consistency between maps in `dense`.

Random proposals and propagation do not check the lead over the second peak in the whole depth range. Wrong measurements are possible on repeating patterns and near object borders. Check the shape and outliers after fusion. Slants are used for matching; normals are not exported to PLY.

On an RTX 3060 in the `cylinder_cli` test the share of correct depths at the edges of the cylinder rose from 39.05% to 75.14%, and with a gap in the mask from 37.69% to 72.16%. These results are for a synthetic texture and known poses.

### Choosing between two depths by masks (`--guide-depth`)

```powershell
& $ur depth out/example out/guided 36 out/view36-guided --use-masks --guide-depth
& $ur dense out/example out/guided out/dense-guided --use-masks --guide-depth
```

With a repeating pattern two depths can give almost the same similarity. Normally a ZNCC difference below 0.04 means the measurement is rejected. With `--guide-depth` Vulkan passes two refined depths to the CPU if the best score is at least 0.8 and its lead over the third is at least 0.04. The same thresholds relative to the third apply to the second candidate. A weak second peak may prevent the choice of the first but is not accepted itself.

The CPU checks both points against all registered masks by the [silhouette filtering rules](#silhouette-filtering). A choice is possible when one candidate passes the check and the other contradicts at least two masks. If at least one candidate is visible in fewer than three frames, the pixel stays without an estimate. Previously unambiguous peaks are kept. Then follow the usual neighbourhood check and, for `dense`, consistency between maps. Wider local support may also keep neighbouring measurements that used to be rejected at this step.

The flag requires `--use-masks`. With `--detail` the check applies at the last level. This level adds 16 bytes per pixel to the Vulkan buffer and the same for the CPU copy. Masks are prepared once per run. In `depth.json` the field `ambiguous_pairs` shows the number of passed pairs and `guided_valid` the number of pixels resolved with masks after the local check and before map fusion.

Silhouettes do not solve the problem of uniform areas without photometric peaks. Pose and mask errors can lead to a wrong choice. The `depth_cli` check uses a plane with a pattern period of three pixels, depth Z = 5 and two side silhouettes. Besides the correct depth, the test checks refusal with a single contradicting silhouette and that unambiguous measurements are kept.

## Formats and fusion

- `depth.pfm` — depth Z along the optical axis in the camera system. Zero means no measurement. `confidence.pfm` — the correlation value, without probability calibration. Both are single-channel PFM, float32 little-endian, rows written bottom to top.
- `depth.png` — visualisation: nearer points are lighter, unreliable ones transparent. Coordinates match the original image before EXIF rotation.
- `depth.json` — numbers of the reference and neighbouring frames starting from one, sizes, camera parameters, depth limits and the number of accepted pixels.
- `view.ply` — the cloud of one map in the world system of `align`. Written by `depth`.
- `dense.ply` — the fusion result. The CPU loads the reference map and up to three neighbours from disk. A point must be confirmed by at least one other map: depth difference up to 1%, reprojection error up to 1.5 working pixels. Coordinates are averaged, colour comes from the reference frame. Every accepted pixel takes part in one group. The order of frames affects the grouping.

## Silhouette filtering

```powershell
& $ur filter-hull out/example out/guided out/detail-dense out/filtered --use-masks
```

The command reads an ASCII `dense.ply` in the UowRum format line by line and uses the active masks of all registered cameras. The order and names of photos are checked against `cameras.json`. PLY has no alignment identifier: choosing a cloud in the same coordinate system is up to the user.

Every mask is reduced to a long side of at most 1600, dilated by two working pixels with a square window and binarised at 128. One bit per pixel of every prepared mask is kept in memory. The check runs on the CPU. Projections behind the camera and outside the photo are skipped. A point is excluded if it falls in the frame of at least three cameras and lies outside the dilated silhouette in at least two of them. With too few cameras the point is kept and counted in `untested`. No new measurements are created. Coordinates, colours and the order of the remaining points are kept.

In the new directory `dense.ply` contains the result and `hull.json` the number of points before and after, the number of untested points and the parameters. The filter does not check depth inside the silhouette, does not detect concavities and does not close holes. A systematic error of masks or poses may remove real details. Compare coverage and shape deviations before and after.

On the `shurik` series the filter kept 546,882 of 588,797 points of the base reconstruction and 3,541,288 of 3,848,908 with `--detail`. On the narrow wrapped part of the chuck in the detailed cloud the number of points deviating by more than 6% from the nominal radius fell from 4469 to 2385. With this part split into 20 intervals along the axis and 72 by angle, the number of cells with three or more points within tolerance fell from 1159 to 1156. The nominal cylinder serves only for diagnostics. Folds of the tape may also exceed the tolerance. On frame 55 the coverage of the whole mask by the projection of the base cloud within two pixels at 640 × 480 fell from 81.16 to 76.76%. Automatic use of the filter is therefore not recommended yet.

## Refining gaps

The experimental command `refine-gaps PROJECT ALIGN_DIR DEPTH_DIR NEW_DIR [--use-masks]` reads `depth.json` and `depth.pfm` from `depth` or from a `frame-N` of `dense`. Use the same project, poses and mask mode. The reference frame and the first two neighbours from the report are taken. All three photos must have the same size, from 13 pixels per side up to 32 MP. The pose of the reference frame can be checked only for maps with `R` and `t`. Neighbour poses come from `ALIGN_DIR`.

1. For every gap with at least 16 measurements in a 33 × 33 window the mean depth is computed. The pixel of the original nearest to the centre of the map element is chosen. There is at most one new point per gap.
2. In Vulkan one workgroup checks 128 inverse depth values within about ±4% of the initial estimate. For each value a frontal plane and 24 slants are checked. ZNCC over 5 × 5 samples with a step of three original pixels is used. Scores ≥ 0.74 in both neighbours, a mean ≥ 0.86 and a lead ≥ 0.04 over all hypotheses farther than eight steps are required. Maxima at the border are rejected.
3. The search is repeated with another reference camera. At least one of the two neighbours must confirm the depth with a difference below 0.5% and a reprojection error up to 1.5 pixels. Coordinates and colour come from the original reference frame.

`gaps.json` gives the number of queries (`queries`), photometric matches (`matched`) and confirmed points (`points`). `additional.ply` may be empty. Source files do not change. New points may duplicate measurements from other maps. At a depth jump the mean may fall between surfaces, and on smooth texture the lead over other hypotheses often fails. The confirmation uses the same three photos.

## Refining a region

```powershell
& $ur refine-region out/example out/guided out/patch-detail/frame-18 out/region-18 1436 1250 420 420 --use-masks
```

The four integers are X, Y of the top left pixel, and the width and height of the region in the **original photo before EXIF rotation**. The origin is (0, 0). The region must fit entirely in the frame, with an area of 1 to 262,144 pixels. The limit restrains the number of GPU queries. For another series give a suitable frame, a region and the same mask mode as in the depth computation.

For every pixel of the region the command finds the nearest map pixel, taking the scale and pixel centres into account. If it has no depth, the query is skipped. A positive depth sets the centre of the search interval. The photometric and reverse checks are the same as steps 2–3 of `refine-gaps`. The matching window may leave the region but must fit in the photo. Some queries are skipped at image edges and outside the mask.

The new directory gets `region.json` with the `region` and counters, and `region.ply` with the confirmed points in the common coordinate system. This is a separate measurement for analysis: the command does not change maps, the cloud or the mesh. Gaps are possible on weakly textured surfaces and with a wrong initial estimate. When merging with other views, take repeated measurements of one surface into account.

## Refining a series

```powershell
& $ur refine-series out/example out/guided out/patch-detail out/refined --use-masks --limit 12
```

`refine-series` needs the `dense` directory with all maps, the source project, the source poses and the same mask mode. `--limit` sets the maximum number of reference frames from 1 to 500 (12 by default). For every map the gaps with at least 16 measurements in a 33 × 33 window are counted. The initial score is the ratio of this number to the sum of such gaps and valid depths. Empty areas near the outline may raise the score: masks are checked during refinement. After every choice the priority of viewpoints with a close optical axis direction is lowered, by at most 65% when they coincide, down to no reduction at 30° and more. Maps without suitable gaps are skipped.

`refine-gaps` is run for every chosen frame. The candidates pass a visibility check against all source maps. Merging uses a common radius: half the median of `median(Z) / fx` over the maps, in reconstruction units. Euclidean distance is checked in a spatial grid, also across cell borders. First the candidates within the radius of source points are excluded. The rest are taken in descending order of confirmations minus contradictions; on a tie the order of frames and pixels is kept. Every accepted point excludes its nearest repeats among the later ones. A single radius may remove close independent details when the capture scale varies strongly.

`dense.ply` contains all source lines in the same order and the new points at the end. `refinement.json` contains the `selected` list, the number of candidates, visibility rejections (`conflicts`), repeats of source (`near_input`) and new (`near_added`) points, the radius and final counters. `frame-N/additional.ply` keeps the candidates before the series checks. To repeat the experiment with another limit, give the original `dense` again: refinement creates no new depth maps.

## Visibility check

```powershell
& $ur filter-visibility out/example out/guided out/patch-detail out/visible
```

The command processes an already fused cloud and reads the maps of reference frames from `frame-N`. Give the original `dense` directory that still has `dense.json`, `dense.ply`, and the `depth.json` and `depth.pfm` of every computed view. The number of points, number of maps, frame numbers, sizes and projection parameters are checked. New maps store `R` and `t` in `depth.json` to check poses against `align`. For older maps without these fields this check is impossible. The number of checked poses is written to `verified_poses`.

For every point its depth Z in every camera is computed. Let D be the measured depth at the nearest pixel.

- With `|D − Z| ≤ 0.01 Z` the camera confirms the point.
- With `D > 1.02 Z` the point is on a part of the ray that must be free. The contradiction counts only if at least seven measurements in a 3 × 3 window, including the central one, differ from D by less than 1% of D.
- If the camera sees a nearer surface, the checked point may be behind it. Such a view is skipped. There is also no vote with zero depth, an incomplete window, or a projection behind the camera or outside the frame.

A point with two or more contradictions is excluded when there are at least as many of them as confirmations. The other points keep their coordinates, colour and line order. `visibility.json` contains the number of input and remaining points, the number of maps, the thresholds and the number of points without votes (`unobserved`). Such points are kept. The filter does not remove inner surfaces hidden by nearer measurements from all sides. Depth errors near thin parts may cause false exclusions.

The CPU computation reads one map at a time per block of up to 1,048,576 points (about 28 MiB for coordinates and counters). The maps are read again for every next block. `tests/visibility_cli.py` checks competing votes, a hidden surface, missing data, single outliers, borders, wrong map parameters and that the source cloud is preserved.

## Verification

`depth_cli` creates a textured plane at Z = 5, four cameras with known poses and one unregistered frame. The test checks depth, masks, coordinates and colour of exported vertices, fusion, refusal on a uniform image and protection of existing results.

On Windows with an RTX 3060, `match-series --all --use-masks --thorough`, `align --guide-masks --refine-focal` and `dense --use-masks` were used for `shurik`. 97 cameras gave 95 maps of 640 × 480. Frames 31 and 32 had no three suitable neighbours. 1,905,073 measurements after local filtering gave 588,797 fused points. Two runs gave the same PLY file. One full `dense` call took about 197 seconds while tests were running in parallel.

Over all 97 cameras 1.39% of dense cloud projections within the image fell outside the masks. The masks were also used in the reconstruction, so this check shows agreement with the silhouettes. Metric accuracy on a real object has not been measured. Outliers and gaps remain on glare, uniform areas and thin parts. This stage does not build a polygon mesh.
