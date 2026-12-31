param([int]$Jobs=8,[string]$Push='')
# Command line core for arm64 phones; run it with adb shell from /data/local/tmp.
$ErrorActionPreference='Stop'
$root=Split-Path -Parent $PSScriptRoot
$tools=Join-Path $root '.tools'
$ndk=Join-Path $tools 'android-ndk-r29'
$archive=Join-Path $tools 'android-ndk-r29.zip'
$env:PATH="$tools\bin;$tools\python\cmake\data\bin;$tools\python\bin;$env:PATH"
function Check { if ($LASTEXITCODE) { exit $LASTEXITCODE } }
if (!(Test-Path "$ndk\source.properties")) {
    if (!(Test-Path $archive)) {
        curl.exe -fsSL --retry 2 -o $archive https://dl.google.com/android/repository/android-ndk-r29-windows.zip
        Check
    }
    tar.exe -xf $archive -C $tools
    Check
}
$common=@('-G','Ninja','-DCMAKE_BUILD_TYPE=Release',"-DCMAKE_TOOLCHAIN_FILE=$($ndk.Replace('\','/'))/build/cmake/android.toolchain.cmake",
    '-DANDROID_ABI=arm64-v8a','-DANDROID_PLATFORM=android-31','-DANDROID_STL=c++_static','-DCMAKE_FIND_ROOT_PATH_MODE_PACKAGE=BOTH')
$cv="$root\build\android-opencv"
if (!(Test-Path "$cv\.ur-built")) {
    cmake -S "$tools\opencv-4.12.0" -B $cv @common '-DBUILD_LIST=core,imgproc,flann,features2d,calib3d' -DBUILD_SHARED_LIBS=OFF `
        -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_opencv_apps=OFF -DBUILD_ANDROID_PROJECTS=OFF `
        -DBUILD_ANDROID_EXAMPLES=OFF -DBUILD_JAVA=OFF -DWITH_OPENCL=OFF -DWITH_ITT=OFF -DWITH_OPENEXR=OFF -DWITH_FFMPEG=OFF `
        -DWITH_OPENJPEG=OFF -DWITH_WEBP=OFF -DWITH_TIFF=OFF -DWITH_JPEG=OFF -DWITH_PNG=OFF -DWITH_PROTOBUF=OFF `
        -DWITH_ANDROID_MEDIANDK=OFF -DWITH_ANDROID_NATIVE_CAMERA=OFF -DOPENCV_GENERATE_SETUPVARS=OFF
    Check
    cmake --build $cv --target opencv_calib3d --parallel $Jobs
    Check
    New-Item -ItemType File -Path "$cv\.ur-built" -Force | Out-Null
}
$nn="$root\build\android-ncnn"
if (!(Test-Path "$nn\install\lib\cmake\ncnn\ncnnConfig.cmake")) {
    cmake -S "$tools\ncnn-20261020" -B $nn @common "-DCMAKE_INSTALL_PREFIX=$nn/install" -DNCNN_VULKAN=ON -DNCNN_SIMPLEVK=ON `
        -DNCNN_SYSTEM_GLSLANG=OFF -DNCNN_SHARED_LIB=OFF -DNCNN_OPENMP=OFF -DNCNN_BUILD_TOOLS=OFF -DNCNN_BUILD_EXAMPLES=OFF `
        -DNCNN_BUILD_BENCHMARK=OFF -DNCNN_BUILD_TESTS=OFF -DNCNN_DISABLE_RTTI=OFF -DNCNN_DISABLE_EXCEPTION=OFF
    Check
    cmake --build $nn --parallel $Jobs --target install
    Check
}
$bin="$root\build\android"
cmake -S $root -B $bin @common "-DOpenCV_DIR=$cv" "-Dncnn_DIR=$nn/install/lib/cmake/ncnn" -DBUILD_TESTING=OFF
Check
cmake --build $bin --parallel $Jobs
Check
if ($Push) {
    & "$tools\platform-tools\adb.exe" push "$bin\uowrum" $Push
    Check
    & "$tools\platform-tools\adb.exe" shell chmod 755 "$Push/uowrum"
}
exit $LASTEXITCODE
