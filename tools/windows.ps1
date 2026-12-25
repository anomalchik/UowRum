param([ValidateSet('build','test')][string]$Action='build', [switch]$Samples)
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
    cmake -S $root -B $bin -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++ "-DUR_TEST_SAMPLES=$localTests" "-DOpenCV_DIR=$cv"
    if ($LASTEXITCODE) { exit $LASTEXITCODE }
    cmake --build $bin --parallel 4
} else {
    ctest --test-dir $bin --output-on-failure
}
exit $LASTEXITCODE
