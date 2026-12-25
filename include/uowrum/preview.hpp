#pragma once
#include <uowrum/project.hpp>
#include <uowrum/gpu.hpp>
namespace ur {
PreviewMesh loadPreview(const fs::path& ply,bool fullCloud=false);
}
