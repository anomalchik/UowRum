param([int]$Jobs=8,[switch]$Install)
# Debug APK: core for arm64, a model view and a list of stages. No Gradle.
$ErrorActionPreference='Stop'
$root=Split-Path -Parent $PSScriptRoot
$tools=Join-Path $root '.tools'
function Check { if ($LASTEXITCODE) { exit $LASTEXITCODE } }
function Get-Tool([string]$folder,[string]$archive,[string]$url,[string]$hash,[string]$into='') {
    if (Test-Path "$tools\$folder") { return }
    if (!(Test-Path "$tools\$archive")) { curl.exe -fsSL --retry 2 -o "$tools\$archive" $url; Check }
    if ((Get-FileHash "$tools\$archive").Hash -ne $hash) { throw "$archive is damaged" }
    tar.exe -xf "$tools\$archive" -C "$tools\$into"
    Check
}
Get-Tool 'jdk-21.0.13.1+2' 'jdk21.zip' 'https://github.com/adoptium/temurin21-binaries/releases/download/jdk-21.0.13.1%2B2/OpenJDK21U-jdk_x64_windows_hotspot_21.0.13.1_2.zip' 'BBEBEA1469996B276683C9299C227B294F85C847039C82633218186A4AD4FBF2'
Get-Tool 'android-16' 'build-tools-36.1.zip' 'https://dl.google.com/android/repository/build-tools_r36.1_windows.zip' '23189D2D52B40A070A05E9CF7E497C9563F67FEE76902E8FD3135EF29EF4DBEB'
Get-Tool 'android-36' 'platform-36.zip' 'https://dl.google.com/android/repository/platform-36_r02.zip' '37607369A28C5B640B3A7998868D45898EBCB777565A0E85F9ACF36F29631D2E'
powershell -NoProfile -ExecutionPolicy Bypass -File "$PSScriptRoot\android.ps1" -Jobs $Jobs
Check
$env:JAVA_HOME="$tools\jdk-21.0.13.1+2"
$env:PATH="$env:JAVA_HOME\bin;$env:PATH"
$sdk="$tools\android-16"
$platform="$tools\android-36\android.jar"
$app="$root\apps\android"
$out="$root\build\apk"
if (Test-Path $out) { Remove-Item $out -Recurse -Force }
New-Item "$out\assets","$out\classes","$out\gen","$out\pack\lib\arm64-v8a" -ItemType Directory -Force | Out-Null
$version=[regex]::Match((Get-Content "$root\CMakeLists.txt" -Raw),'UowRum VERSION (\d+)\.(\d+)\.(\d+)').Groups
$name="$($version[1]).$($version[2]).$($version[3])"
# The number of the build is the number of commits.
$git=(Get-Command git -ErrorAction SilentlyContinue).Source
if (!$git) { $git=Get-ChildItem "$env:LOCALAPPDATA\GitHubDesktop\app-*\resources\app\git\cmd\git.exe" -ErrorAction SilentlyContinue | Select-Object -Last 1 -ExpandProperty FullName }
if (!$git) { throw 'Git is required to number the build' }
$build=[int](& $git -C $root rev-list --count HEAD)
Check
$code=([int]$version[1].Value*10000+[int]$version[2].Value*100+[int]$version[3].Value)*10000+$build
Copy-Item "$root\res\strings\*.json" "$out\assets"
Copy-Item "$root\res\android" "$out\res" -Recurse
python "$PSScriptRoot\icons.py" android "$app\java" "$out\res\drawable"
Check
& "$sdk\aapt2.exe" compile --dir "$out\res" -o "$out\res.zip"
Check
& "$sdk\aapt2.exe" link -o "$out\base.apk" -I $platform --manifest "$app\AndroidManifest.xml" -A "$out\assets" --java "$out\gen" `
    --min-sdk-version 31 --target-sdk-version 34 --version-code $code --version-name "$name ($build)" --debug-mode "$out\res.zip"
Check
$sources=Get-ChildItem "$app\java","$out\gen" -Recurse -Filter *.java | ForEach-Object FullName
javac -encoding UTF-8 --release 17 -classpath $platform -d "$out\classes" @sources
Check
$classes=Get-ChildItem "$out\classes" -Recurse -Filter *.class | ForEach-Object FullName
java -cp "$sdk\lib\d8.jar" com.android.tools.r8.D8 --min-api 31 --lib $platform --output "$out\pack" @classes
Check
Copy-Item "$root\build\android\libuowrum_app.so" "$out\pack\lib\arm64-v8a"
# A library missing from the package is otherwise noticed only on the phone.
$readelf=(Get-ChildItem $tools -Recurse -Filter llvm-readelf.exe | Select-Object -First 1).FullName
$system='libc.so','libm.so','libdl.so','liblog.so','libandroid.so','libvulkan.so','libz.so','libjnigraphics.so'
$packed=Get-ChildItem "$out\pack\lib\arm64-v8a\*.so"
foreach ($line in & $readelf -d $packed.FullName | Select-String 'NEEDED.*\[(.+)\]') {
    $library=$line.Matches[0].Groups[1].Value
    if ($library -notin $system -and $library -notin $packed.Name) { throw "The package lacks $library" }
}
# The library is stored without compression, so Android maps it straight from the APK.
jar --update --no-manifest --no-compress --file "$out\base.apk" -C "$out\pack" .
Check
& "$sdk\zipalign.exe" -f -P 16 4 "$out\base.apk" "$out\aligned.apk"
Check
$key="$tools\debug.keystore"
if (!(Test-Path $key)) {
    keytool -genkeypair -keystore $key -storepass android -alias debug -keyalg RSA -keysize 2048 -validity 10000 -dname 'CN=UowRum Debug'
    Check
}
java -jar "$sdk\lib\apksigner.jar" sign --ks $key --ks-pass pass:android --out "$out\UowRum-$name-$build.apk" "$out\aligned.apk"
Check
"$out\UowRum-$name-$build.apk"
if ($Install) {
    & "$tools\platform-tools\adb.exe" install -r "$out\UowRum-$name-$build.apk"
    Check
}
exit 0
