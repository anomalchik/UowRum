# Triangle mesh

The `mesh` command uses poses from `align` and measurements from `dense`. A cloud from `refine-series` can be given separately. In both cases the original depth maps `frame-N/depth.pfm` and their reports are required. Photos are loaded only with `--photo-colors`.

```powershell
& $ur mesh out/example out/guided out/patch-detail out/surface
& $ur mesh out/example out/guided out/patch-detail out/surface-refined --refined out/refined
& $ur mesh out/example out/guided out/patch-detail out/surface-adaptive --refined out/refined --adaptive
& $ur mesh out/example out/guided out/patch-detail out/surface-color --refined out/refined --adaptive --photo-colors
& $ur mesh out/example out/guided out/patch-detail out/surface-detail --refined out/refined --adaptive --multiscale --relief --denoise --photo-colors
```

Open `mesh.ply` in a viewer that supports binary PLY and vertex colours. `mesh.json` contains the number of input points, oriented samples, maps and verified poses, the grid step, the cleaning threshold, and the number of vertices, triangles and connected components. The source directories are preserved. The output directory must be new.

## Parameters

- `--voxel SIZE` — step in reconstruction coordinates. Without a scale calibration it cannot be converted to millimetres. By default the median of positive depths divided by the horizontal focal length in pixels is taken for each map, and the step is 2.5 times the median of these values. The value from `mesh.json` can be used for comparisons. Decrease the step for finer details; with sparse observations this may increase the number of gaps.
- `--min-faces N` — minimum number of triangles in a component, 500 by default. Connectivity is defined by shared vertices. A value of 1 keeps even single triangles.
- `--refined DIR` — the `refine-series` result for the same reconstruction. Point counters in the reports are checked. They do not guarantee identical source data. Poses cannot be checked for old maps without `R` and `t`.
- `--adaptive` — experimental adaptation of the radius used to estimate the local plane. The grid step stays common. To compare modes use the same `--voxel` and different output directories. The mode is stored in the `adaptive` field of `mesh.json`.
- `--relief` — an extra estimate of fine relief, requires `--adaptive`. In dense areas the program checks one more plane within 2.5 steps. Its contribution depends on density and on agreement with the adaptive estimate. The correction is off when they differ by less than 0.035 of a step or by more than half a step. This pass creates no new nodes in gaps. It may increase roughness on noisy surfaces. `relief` is written to `mesh.json`.
- `--multiscale` — an experimental option for `--adaptive`. If the standard estimate fails, the program tries a plane with a radius of 10 steps when there is a sample closer than 1.8 steps. This helps with gaps but may distort the silhouette and the shape near edges. Together with `--relief` it narrows the Gaussian window from σ = 0.8 to 0.6 of a step and allows corrections below 0.035 of a step. On test notches with a period of six steps and smoothing on, about 50% of the amplitude is kept instead of 44% with plain `--relief`. On a noisy plane the mean absolute error grew 1.68 times. The mode is written to `mesh.json`.
- `--denoise` — two passes of mesh filtering after small components are removed, one with `--multiscale --relief`. Works without `--adaptive` too. The `denoise` field is written to `mesh.json`. Off by default: reducing roughness also removes some height from narrow ridges.
- `--photo-colors` — refines vertex colours from the photos after the surface is built. Needs the photos, and the masks if `dense` used them. In the report `photo_colors` shows the mode and `recolored` the number of vertices with a confirmed colour.

## Algorithm

1. The points in every occupied voxel are averaged together with their colour. The centre is projected onto every available map. If the measured depth differs by less than 0.4%, a vector opposite to the optical axis of the camera is added to the viewing direction. Samples without a stable direction are skipped.
2. At the grid nodes a plane is computed from the weighted covariance of the samples within five steps. Weights depend on the distance and on the number of points in the voxel, capped at eight. The sign of the normal follows the viewing directions. Nodes are excluded if there is no sample closer than 2.5 steps, the support area is small, the plane is poorly defined or the orientation is ambiguous.
3. The field of signed distances to the planes is computed in blocks of 12 × 12 × 12 cubes with a shared border. A zero contour is built in cubes with eight valid corners. Edge intersections are reused between cubes and blocks. On ambiguous faces the intersections around negative corners are connected. The contours are split into triangles and small components are removed.
4. The result is written as binary little-endian PLY: XYZ `float`, RGB `uchar`, faces with three `int` indices. Colour is interpolated from the nearest samples. There is no UV or photo atlas yet.

## Adaptive estimate

Two more groups of measurements are accumulated for every node. For a dense sample a plane over the points within 3.5 steps is used. Its contribution to the field grows smoothly with the total weight of the measurements and falls with the distance from the nearest sample. If it differs from the main estimate by two steps or more, the narrow estimate is dropped.

If the main plane fails the check, a radius of 7.5 steps is allowed. The nearest sample must be closer than 3.75 steps. The spread of the measurements and the orientation are checked, and the shift of the sample centre along the plane is limited to 2.5 steps. This lowers the risk of extending the surface past an edge. Over small openings support from both sides may create a bridge. Check the real slits and holes of the object. The extended estimate needs more computation and memory.

## Geometry filtering

With `--denoise` vertices move along their normals, taking edge neighbours into account. The weight of a neighbour falls with the distance, the deviation from the tangent plane and the angle between normals. The shift per pass is limited to 0.08 of the grid step. If a triangle would rotate by more than about 15° or its projection onto the previous plane would shrink more than twofold, the moves of its vertices are cancelled and the neighbouring faces are checked again.

Hole borders do not move. Face indices and vertex colours are kept. The filter uses only mesh geometry and needs extra memory for the list of directed edges, normals and shifts.

## Projective TSDF

```powershell
& $ur mesh out/example out/guided out/patch-detail out/tsdf-1 --tsdf --tsdf-cache out/cache --denoise
# After an interruption: the same cache, a new output directory
& $ur mesh out/example out/guided out/patch-detail out/tsdf-2 --tsdf --tsdf-cache out/cache --denoise
```

With `--tsdf` the nodes closer than two steps to oriented cloud samples are active. For every camera the program computes the difference between measured and projected Z. Outside a band of three steps the observation is ignored. Inside it the weight falls linearly with the distance and depends on the agreement of viewing directions. At least two confirmations are required. The zero contour is extracted from cubes with eight supported nodes. Areas without support stay open. Sparse maps typically give extra gaps. `--adaptive` and `--relief` apply only to local planes.

The CPU processes up to 512 blocks of 12³ cells per pass. Samples, the block index and the growing mesh stay in memory. Depth maps are read in turn for every batch of blocks. `--tsdf-cache` stores the computed distances in a separate subdirectory, one file per batch (up to 4.3 MiB). The subdirectory name depends on the algorithm version, step, poses, projections, depths and oriented samples. Finished files are published by renaming; temporary files left by an interruption are ignored. A bad checksum stops the run. The cache is meant for trusted local data.

A repeated run recomputes the index and checks the source data. Triangle extraction, filtering and colouring are done again. `mesh.json` contains `batches` and `reused_batches`. For local planes both are zero.

## Colour refinement

With `--photo-colors` every vertex is projected into the frames at the resolution of the depth maps. A candidate must lie inside the mask if it is active. The depth difference must be below 0.5% and the cosine of the angle between the normal and the direction to the camera above 0.45. The program picks up to three views by angle, projection size and depth agreement. The median of every channel is taken for three views, the mean for two. With fewer confirmations the cloud colour is kept.

This pass keeps coordinates and face indices. The number of vertices limits the colour resolution; glare or different exposure may cause colour transitions. Normals, up to three candidates per vertex and the data of one photo are kept in addition.

## Checking periodic relief

To diagnose repeating notches, fix the period from a photo before analysing depths. Project the measurements into one reference frame, exclude the background and the far wall. For every stage save a CSV without a header: the transverse coordinate relative to the axis of the strip, the longitudinal coordinate (both in pixels) and the depth Z of the reference camera. For example, for 12 periods of 22.5 pixels starting at 14:

```powershell
python tools/relief_profile.py samples.csv --pitch 22.5 --start 14 --cycles 12
```

The script needs NumPy. In every segment two periods long it fits a quadratic surface and a sinusoid of fixed frequency together, suppressing outliers. Segments with insufficient coverage are excluded. `block_indices` allows comparing the same segments. `amplitude` is the modulus of the mean coefficient vector in units of Z, `phase_cycles` is the position of the ridge nearest to the camera in fractions of a period. `coherence` is close to one when the phases agree inside the strip. Also check that phases agree between groups of cameras: colour stripes and matching errors can give a periodic signal even on a plane. The amplitude does not give the physical height of a notch.

## Limitations

The method is experimental. Local planes smooth narrow ridges and may join close surfaces. Areas without observations and holes are deliberately not closed by a separate pass. A closed mesh, absence of self-intersections and suitability for printing are not guaranteed.

Samples, block lists, vertices and faces are held in memory. One depth map is loaded at a time, the distance field is stored for one block. Safety limits: 4 million occupied voxels, 500 thousand blocks and 6 million vertices before cleaning. Increase the step when they are exceeded. These limits do not guarantee a given memory budget on a device.

`tests/mesh_cli.py` checks the height of a ridge, that the gap between parts is kept and that an area with locally missing measurements is restored. It also checks that there are no seams inside a plane, face orientation, colour, repeatability, processing of a refined cloud and refusal when poses do not match.
