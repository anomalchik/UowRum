"""Package an existing local desktop build and dependency notices."""
from hashlib import sha256
from pathlib import Path
import re
import urllib.request
from zipfile import ZIP_DEFLATED, ZipFile

root=Path(__file__).resolve().parents[1]
build=root/"build/windows"
deps=build/"_deps"
sdk=root/".tools"
output=root/"out"
output.mkdir(exist_ok=True)
version=re.search(r"^CMAKE_PROJECT_VERSION:STATIC=([\d.]+)$",(build/"CMakeCache.txt").read_text(),re.M)[1]
target=output/f"UowRum-{version}-windows-x64.zip"
slint=output/"slint-royalty-free.md"
if not slint.exists():
    url="https://raw.githubusercontent.com/slint-ui/slint/v1.19.1/LICENSES/LicenseRef-Slint-Royalty-free-2.0.md"
    with urllib.request.urlopen(url,timeout=30) as response:
        slint.write_bytes(response.read())
if sha256(slint.read_bytes()).hexdigest()!="5167f5056e850419106ab6265efbdca7cba4d99c849d1445ca0bbf6a1e2315fe":
    raise RuntimeError("Unexpected Slint license")
notices={
    "Slint.md":slint,
    "Slint-thirdparty.md":sdk/"slint/licenses/THIRDPARTY.md",
    "OpenCV.txt":sdk/"opencv-4.12.0/LICENSE",
    "zlib.txt":sdk/"opencv-4.12.0/3rdparty/zlib/LICENSE",
    "LLVM.txt":sdk/"llvm-mingw-20261215-ucrt-x86_64/LICENSE.TXT",
    "Vulkan.md":deps/"headers-src/LICENSE.md",
    "Apache-2.0.txt":deps/"headers-src/LICENSES/Apache-2.0.txt",
    "Vulkan-MIT.txt":deps/"headers-src/LICENSES/MIT.txt",
    "volk.md":deps/"volk-src/LICENSE.md",
    "json.txt":deps/"json-src/LICENSE.MIT",
    "miniz.txt":deps/"miniz-src/LICENSE",
    "stb.txt":deps/"stb-src/LICENSE",
    "ncnn.txt":sdk/"ncnn-20261020/LICENSE.txt",
    "glslang.txt":sdk/"ncnn-20261020/glslang/LICENSE.txt",
    "xatlas.txt":deps/"xatlas-src/LICENSE",
    "PoissonRecon.txt":deps/"poisson-src/LICENSE",
    "meshoptimizer.md":deps/"meshoptimizer-src/LICENSE.md",
}
temp=target.with_suffix(".zip.tmp")
with ZipFile(temp,"w",ZIP_DEFLATED) as z:
    for name in ["uowrum-desktop.exe","uowrum.exe","slint_cpp.dll"]:
        z.write(build/name,name)
    z.write(root/"README.md","README.md")
    z.write(root/"tools/register-uow.ps1","register-uow.ps1")
    for name,path in notices.items():
        z.write(path,"licenses/"+name)
with ZipFile(temp) as z:
    if z.testzip() is not None:
        raise RuntimeError("Package CRC mismatch")
temp.replace(target)
print(target,target.stat().st_size,sha256(target.read_bytes()).hexdigest())
