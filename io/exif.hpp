#pragma once
#include <uowrum/project.hpp>

namespace ur {
// JPEG APP1 only. Missing tags leave fields empty, malformed TIFF raises runtime_error.
Metadata readJpegMetadata(const fs::path& path);
}
