param([int]$Jobs=8)
$ErrorActionPreference='Stop'
$root=Split-Path -Parent $PSScriptRoot
$tools=Join-Path $root '.tools'
$env:PATH="$tools\llvm-mingw-20261215-ucrt-x86_64\bin;$tools\python\cmake\data\bin;$tools\python\bin;$env:PATH"
$src=Join-Path $tools 'opencv-4.12.0'
$build=Join-Path $root 'build\opencv'
$zip=Join-Path $tools 'opencv.zip'
if (!(Test-Path $zip)) {
    New-Item -ItemType Directory -Force $tools | Out-Null
    curl.exe -fsSL --retry 2 -o $zip https://codeload.github.com/opencv/opencv/zip/refs/tags/4.12.0
    if ($LASTEXITCODE) { exit $LASTEXITCODE }
}
if ((Get-FileHash $zip).Hash -ne 'FA3FAF7581F1FA943C9E670CF57DD6BA1C5B4178F363A188A2C8BFF1EB28B7E4') {
    throw 'Unexpected OpenCV archive SHA256'
}
if (!(Test-Path "$src\CMakeLists.txt")) {
    tar.exe -xf $zip -C $tools
    if ($LASTEXITCODE) { exit $LASTEXITCODE }
}
# OpenCV 4.12 uses std::back_inserter without its owning header on libc++.
$stereo=Join-Path $src 'modules\calib3d\src\stereo_geom.cpp'
$text=[IO.File]::ReadAllText($stereo)
if (!$text.Contains('#include <iterator>')) {
    [IO.File]::WriteAllText($stereo,"// UowRum: libc++ portability fix`n#include <iterator>`n"+$text)
}
cmake -S $src -B $build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++ `
    '-DBUILD_LIST=core,imgproc,flann,features2d,calib3d' -DBUILD_SHARED_LIBS=OFF `
    -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_opencv_apps=OFF `
    -DWITH_IPP=OFF -DWITH_OPENCL=OFF -DWITH_ITT=OFF -DWITH_OPENEXR=OFF -DWITH_FFMPEG=OFF `
    -DWITH_MSMF=OFF -DWITH_DSHOW=OFF -DWITH_OPENJPEG=OFF -DWITH_WEBP=OFF -DWITH_TIFF=OFF `
    -DWITH_JPEG=OFF -DWITH_PNG=OFF -DWITH_LAPACK=OFF -DWITH_PROTOBUF=OFF -DCPU_DISPATCH= `
    -DENABLE_PRECOMPILED_HEADERS=ON -DOPENCV_GENERATE_SETUPVARS=OFF
if ($LASTEXITCODE) { exit $LASTEXITCODE }
cmake --build $build --target opencv_calib3d --parallel $Jobs
exit $LASTEXITCODE
