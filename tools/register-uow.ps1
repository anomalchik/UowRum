[CmdletBinding(SupportsShouldProcess)]
param(
    [string]$Executable = (Join-Path $PSScriptRoot 'uowrum-desktop.exe'),
    [string]$RegistryRoot = 'HKCU:\Software\Classes'
)
$ErrorActionPreference = 'Stop'
$exe = (Get-Item -LiteralPath $Executable).FullName
$classes = $RegistryRoot
$id = 'UowRum.Project'
if ($PSCmdlet.ShouldProcess($exe, 'Register .uow and .uowz for the current Windows user')) {
    function Set-DefaultValue($key, $data) {
        $path = Join-Path $classes $key
        if (!(Test-Path -LiteralPath $path)) { New-Item -Path $path -Force | Out-Null }
        Set-Item -LiteralPath $path -Value $data
    }
    Set-DefaultValue $id 'UowRum Project'
    Set-DefaultValue "$id\DefaultIcon" ('"{0}",0' -f $exe)
    Set-DefaultValue "$id\shell\open\command" ('"{0}" "%1"' -f $exe)
    Set-DefaultValue '.uow' $id
    Set-DefaultValue '.uowz' $id
    Add-Type -Namespace UowRum -Name Shell -MemberDefinition @'
[System.Runtime.InteropServices.DllImport("shell32.dll")]
public static extern void SHChangeNotify(int eventId, uint flags, System.IntPtr item1, System.IntPtr item2);
'@
    [UowRum.Shell]::SHChangeNotify(0x08000000, 0, [IntPtr]::Zero, [IntPtr]::Zero)
}
