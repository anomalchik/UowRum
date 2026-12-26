param([ValidateSet('build','test')][string]$Action='build', [switch]$Samples, [switch]$Desktop)
$ErrorActionPreference='Stop'
$root=Split-Path -Parent $PSScriptRoot
$bin=Join-Path $root 'build\windows'
$tools=Join-Path $root '.tools'
$llvm=Join-Path $tools 'llvm-mingw-20261215-ucrt-x86_64\bin'
$env:PATH="$llvm;$tools\bin;$tools\python\cmake\data\bin;$tools\python\bin;$env:PATH"
if ($Action -eq 'build') {
    $localTests=if ($Samples) { 'ON' } else { 'OFF' }
    $cv=Join-Path $root 'build\opencv'
    if (!(Test-Path "$cv\OpenCVConfig.cmake") -or !(Test-Path "$cv\.ur-built")) {
        & "$PSScriptRoot\opencv.ps1"
        if ($LASTEXITCODE) { exit $LASTEXITCODE }
        New-Item -ItemType File -Path "$cv\.ur-built" -Force | Out-Null
    }
    if (!(Test-Path "$root\build\ncnn\install\lib\cmake\ncnn\ncnnConfig.cmake")) {
        & "$PSScriptRoot\ncnn.ps1"
        if ($LASTEXITCODE) { exit $LASTEXITCODE }
    }
    if ($Desktop -and !(Test-Path "$tools\slint\lib\slint_cpp.dll")) {
        $archive="$tools\slint-sdk.exe"
        $seven=Join-Path $env:ProgramFiles '7-Zip\7z.exe'
        if (!(Test-Path $seven)) { throw 'Install 7-Zip to extract the Slint SDK' }
        if (!(Test-Path $archive)) {
            Invoke-WebRequest -UseBasicParsing 'https://github.com/slint-ui/slint/releases/download/v1.19.1/Slint-cpp-1.19.1-win64-MSVC-AMD64.exe' -OutFile $archive
        }
        if ((Get-FileHash $archive).Hash -ne '0F859DAD80517120094CCE5ACACE65C4CACE24BD25329F29806AD1D8C561A4BE') {throw 'Bad Slint SDK checksum'}
        & $seven x $archive "-o$tools\slint" -y
        if ($LASTEXITCODE) { exit $LASTEXITCODE }
    }
    cmake -S $root -B $bin -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++ "-DUR_TEST_SAMPLES=$localTests" "-DOpenCV_DIR=$cv" "-Dncnn_DIR=$root/build/ncnn/install/lib/cmake/ncnn" "-DUR_DESKTOP=$($Desktop.IsPresent)" "-DSlint_DIR=$tools/slint/lib/cmake/Slint"
    if ($LASTEXITCODE) { exit $LASTEXITCODE }
    cmake --build $bin --parallel 4
} else {
    ctest --test-dir $bin --output-on-failure
}
exit $LASTEXITCODE
