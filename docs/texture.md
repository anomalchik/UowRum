# Exporting a textured mesh

`texture PROJECT ALIGN_DIR DENSE_DIR MESH_DIR NEW_DIR [--size N]` reads the binary PLY from `mesh` together with `mesh.json`. It needs the original photos, the masks if `dense` used them, and maps with saved poses. The command checks the parameters and poses of every map, the photo order and the number of maps of the mesh. Directories from different runs with the same number of cameras may be incompatible: keep the results of one pass together.

`--size` sets the side of the square atlas: 256, 512, 1024, 2048 or 4096 (default). xatlas computes the unwrapping and packs the islands. Vertices are duplicated at seams with the same positions and normals. Export is limited to two million source vertices and three million triangles. Large meshes and a 4096 atlas need a lot of RAM.

Up to three views are chosen for each vertex by normal direction, projection resolution and depth agreement within 0.7%. Inside a triangle the weights and the position in space are interpolated. A second depth check with a 1% tolerance rejects occluded areas. All four pixels of a bilinear sample must be inside the active mask. Photos are opened one at a time at full resolution. Interpolation and blending are done in linear RGB, the PNG is saved in sRGB. External ICC profiles and exposure differences are not compensated.

Without confirmation the interpolated vertex colour is used. In `texture.json` the fields `photo_texels` and `fallback_texels` count only texel centres inside triangles, without padding. Small islands, seams, glare and pose errors can reduce sharpness. No triangles are added in open parts of the mesh.

`model.glb` contains indexed geometry, normals, UV and the embedded `texture.png`. It uses a right-handed coordinate system with the transform `(X, −Y, −Z)`: up is the negative Y of the reconstruction. There is no link to gravity. Without a known measurement one reconstruction unit is written as one metre by convention. `asset.extras` contains `metricScaleKnown: false` and `metresPerUnit: 1`. Vertex colour is not multiplied by the texture again.
