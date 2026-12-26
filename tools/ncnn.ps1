$ErrorActionPreference='Stop'
$root=Split-Path -Parent $PSScriptRoot
$tools=Join-Path $root '.tools'
$archive=Join-Path $tools 'ncnn-20261020-full-source.zip'
$source=Join-Path $tools 'ncnn-20261020'
$build=Join-Path $root 'build\ncnn'
if (!(Test-Path $archive)) {
    $ProgressPreference='SilentlyContinue'
    Invoke-WebRequest -UseBasicParsing 'https://github.com/Tencent/ncnn/releases/download/20261020/ncnn-20261020-full-source.zip' -OutFile $archive
}
if ((Get-FileHash $archive).Hash -ne '699D9ACC67489EEE0993A551CA1EBC247BBF0F4E33BABE1DEC810E6A9A52B988') {throw 'Bad ncnn checksum'}
if (!(Test-Path "$source\CMakeLists.txt")) {
    Expand-Archive $archive $source -Force
    # Some archives contain one top-level folder.
    if (!(Test-Path "$source\CMakeLists.txt")) {
        $inner=Get-ChildItem $source -Directory | Select-Object -First 1
        Get-ChildItem $inner.FullName -Force | Move-Item -Destination $source
    }
}
cmake -S $source -B $build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++ `
    "-DCMAKE_INSTALL_PREFIX=$build/install" -DNCNN_VULKAN=ON -DNCNN_SIMPLEVK=ON -DNCNN_SYSTEM_GLSLANG=OFF -DNCNN_SHARED_LIB=OFF `
    -DNCNN_OPENMP=OFF -DNCNN_BUILD_TOOLS=OFF -DNCNN_BUILD_EXAMPLES=OFF -DNCNN_BUILD_BENCHMARK=OFF -DNCNN_BUILD_TESTS=OFF `
    -DNCNN_AVX512=OFF -DNCNN_DISABLE_RTTI=OFF -DNCNN_DISABLE_EXCEPTION=OFF
if ($LASTEXITCODE) { exit $LASTEXITCODE }
cmake --build $build --parallel 6 --target install
exit $LASTEXITCODE
