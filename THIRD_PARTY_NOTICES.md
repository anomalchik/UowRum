# Dependencies

Pinned sources and SHA-256 digests: `cmake/Dependencies.cmake`. License files below are relative to the configured CMake build directory.

| Component | Revision | License file |
|---|---|---|
| Khronos Vulkan-Headers | v1.3.296 | `_deps/headers-src/LICENSE.md`, `_deps/headers-src/LICENSES/Apache-2.0.txt` |
| volk | 1.3.295 | `_deps/volk-src/LICENSE.md` (MIT) |
| stb_image, stb_image_write | 21866938dc8288aec83f31bb02e655a0d3847cd7 | `_deps/stb-src/LICENSE` (MIT option) |
| JSON for Modern C++ | v3.12.0 | `_deps/json-src/LICENSE.MIT` |
| xatlas | f700c7790aaa030e794b52ba7791a05c085faf0c | `_deps/xatlas-src/LICENSE` (MIT); retain the notices in `source/xatlas/xatlas.cpp` for thekla_atlas and Fast-BVH |
| OpenCV | 4.12.0 (Windows script) | Apache-2.0, `.tools/opencv-4.12.0/LICENSE` relative to repository root |
| ncnn with bundled glslang | 20261020, built from source by `tools/ncnn.ps1` | `.tools/ncnn-20261020/LICENSE.txt` (BSD-3-Clause), `.tools/ncnn-20261020/glslang/LICENSE.txt` |
| IS-Net general use weights (optional, separate download) | [xuebinqin/DIS](https://github.com/xuebinqin/DIS), ONNX export from [rembg v0.0.0](https://github.com/danielgatis/rembg/releases/tag/v0.0.0), converted with pnnx 20261020 and `tools/pack_model.py` | Apache-2.0 |
| PoissonRecon | 18.76, commit `e4e4698`, pinned in `cmake/Dependencies.cmake` | MIT, `LICENSE` |
| meshoptimizer | 1.3, pinned in `cmake/Dependencies.cmake` | MIT, `LICENSE.md` |
| Slint (optional desktop) | 1.19.1, `tools/windows.ps1` pins the Windows SDK | `.tools/slint/licenses/LICENSE.md` and `THIRDPARTY.md`, relative to repository root. [Licensing options and attribution terms](https://github.com/slint-ui/slint/blob/v1.19.1/LICENSE.md). The viewer displays “Made with Slint”. |

`tools/opencv.ps1` pins the OpenCV archive and adds an explicit `<iterator>` include to the local `stereo_geom.cpp` for libc++ compatibility. For system OpenCV packages retain the supplied notices for their components.

Keep the applicable copyright notices and license texts with any binary distribution. The local compiler, shader compiler, build tools, test dependencies and sample photographs are not part of the source distribution.

## ARCore SDK 1.58.0 (Android application only)

Copyright Google LLC, https://github.com/google-ar/arcore-android-sdk. Its use is governed by the licence in that repository and the ARCore Additional Terms of Service, https://developers.google.com/ar/develop/terms.

Guided capture runs on Google Play Services for AR (ARCore), which is provided by Google LLC and governed by the Google Privacy Policy, https://policies.google.com/privacy.
