# 0001. Boundaries of the engine and platform adapters

Status: accepted for the prototype.

## Context

The CLI and the future Slint and Android apps must match photos with masks in the same way. Browsing the list of photos must work before Vulkan is loaded and without neural networks.

## Decision

| CMake target | Responsibility | Dependencies |
|---|---|---|
| `ur_core` | Project types, mask matching, pinhole model, coordinate transforms, pair generator | C++20 standard library |
| `ur_io` | Directory listing, header checks, decoding of one view, JSON and PNG | `ur_core`, private stb and nlohmann/json |
| `ur_gpu` | GPU discovery, running SPIR-V, synchronisation and returning the result | Private Vulkan-Headers and volk |
| `ur_vision` | SIFT, mutual descriptor check, fundamental matrix and homography | `ur_core`, private OpenCV |
| `ur_pipeline` | Analysis of a pair and a series, CSV, visualisation | `ur_vision`, `ur_io`, `ur_gpu`, private OpenCV |
| `uowrum` | Arguments, messages, order of calls | `ur_io`, `ur_gpu`, `ur_pipeline` |

The public headers in `include/uowrum` contain no Vulkan, JSON, GUI or JNI types. `Scan` describes proposed pairs, `Project` stores only accepted ones. Schemas 1 and 2 refer to sources by paths relative to the project and allow absolute paths across drives. Schema 2 adds JPEG metadata. Import does not decode the whole series into RAM. Output goes to a new directory, and the manifest is published by renaming.

The camera model works in original coordinates before EXIF, with the centre of the first pixel at (0, 0) and depth along Z. The `Orientation` transform links them to viewing coordinates. An EXIF reflection does not change the camera coordinate system. The list of pairs is produced on demand through a callback: the consumer can stop the enumeration without building the full matrix.

## Limitations and reasons to reconsider

- GPU operations are synchronous. volk uses a shared function table, so context creation and execution are serialised. A series of pairs reuses one Vulkan context, buffer and pipeline. Inside `withMatcher` it is forbidden to re-enter the GPU or to keep the passed handler after the call ends. Parallel work needs per-device function tables and a queue scheduler.
- The preview uses packed RGB and a mask. For reconstruction, store the mask as a separate observation channel; a transparent PNG is for visual checks and does not replace the original photo.
- A cache requires stable photo identifiers, hashes, EXIF handling and an algorithm version first. Automatic generation must be provided separately, without reading reference masks.
- When the GUI is connected, move task execution from the CLI into a shared service with progress and cancellation. For Android, wrap it in a C ABI and JNI. Platform code stays outside the engine.
