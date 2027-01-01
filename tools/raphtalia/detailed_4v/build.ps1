param([Parameter(Mandatory)][string]$Work,[string]$Release="build/vs-release",[switch]$GripOnly)
$ErrorActionPreference = 'Stop'
$workDir = (Resolve-Path -LiteralPath $Work).Path
$root = (Resolve-Path "$PSScriptRoot/../../..").Path
$release = (Resolve-Path -LiteralPath $Release).Path
$vcpkg = "$root/build/vs-release/vcpkg_installed/x64-windows"
if (!(Get-Command cl.exe -ErrorAction SilentlyContinue)) {
    $installer = [Environment]::GetFolderPath('ProgramFilesX86')
    $vs = & "$installer\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
    Import-Module "$vs\Common7\Tools\Microsoft.VisualStudio.DevShell.dll"
    Enter-VsDevShell -VsInstallPath $vs -SkipAutomaticLocation -DevCmdArguments '-arch=x64 -host_arch=x64'
}
$flags = @('/nologo','/std:c++20','/utf-8','/EHsc','/MP','/O2','/MD','/DNDEBUG','/DNOMINMAX','/DWIN32_LEAN_AND_MEAN',
    '/permissive-','/Zc:__cplusplus','/W4',"/external:I$vcpkg/include",'/external:W0')
$libs = @((Get-Item "$vcpkg/lib/assimp-*-mt.lib").FullName,"$vcpkg/lib/glm.lib")
foreach ($name in 'model_import','model','animation','embodiment','render','core','runtime','events','world') {
    $flags += "/I$root/libs/$name/include"
    if ($name -ne 'runtime') { $libs += "$release/libs/$name/julia_$name.lib" }
}
$oldPath = $env:Path
Push-Location -LiteralPath $workDir
try {
    $env:Path = "$release/tools;$oldPath"
    & cl.exe @flags "$PSScriptRoot/grip.cpp" "$PSScriptRoot/../detailed_2a/reach.cpp" "/Fe:grip.exe" @libs
    if ($LASTEXITCODE) { throw 'Compilation failed' }
    if ($GripOnly) { return }
    & cl.exe @flags "$PSScriptRoot/surface.cpp" "/Fe:surface.exe" @libs
    if ($LASTEXITCODE) { throw 'Surface compilation failed' }
} finally {
    Pop-Location
    $env:Path = $oldPath
}
