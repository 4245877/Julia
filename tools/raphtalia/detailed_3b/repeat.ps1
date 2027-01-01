# Run in Windows PowerShell from the project root. Never rebuild or replace 3A.
param(
    [string]$Work = (Join-Path $env:TEMP ("Julia-3B-" + [guid]::NewGuid().ToString("N"))),
    [string]$Blender = 'C:\Program Files (x86)\Steam\steamapps\common\Blender\blender.exe',
    [string]$Sculpture = 'F:\Work\Raphtalia Model\Raphtalia_v9.blend',
    [switch]$SkipGallery
)
$ErrorActionPreference = 'Stop'
if (Test-Path -LiteralPath $Work) { throw 'Choose a new directory' }
$Work = (New-Item -ItemType Directory -Path $Work).FullName
$d = $PSScriptRoot
$dest = "$Work/Detailed-3B"
$src = "$Work/Detailed_3A"
$exe = 'build/vs-release/tools/julia_detailed_2a.exe'
$flags = @('-b','--factory-startup','-noaudio','--disable-autoexec','--python-exit-code','1')
function Invoke-3BScene([string]$File, [string]$Script, [string[]]$Options) {
    & $Blender @flags "$File.blend" -P "$d/$Script.py" -- @Options
    if ($LASTEXITCODE) { throw "Blender failed $Script" }
}
function Invoke-3BPython([string]$Script, [string[]]$Options) {
    & python -B "$d/$Script.py" @Options
    if ($LASTEXITCODE) { throw "Python failed $Script" }
}
function Invoke-3BProbe([string]$File, [string]$Tag, [string]$Folder, [string]$Log) {
    & $exe "$File.fbx" "$Work/$Folder/samples" --samples | Tee-Object -FilePath "$Work/$Log.log" | Select-Object -Last 1
    if ($LASTEXITCODE) { throw "Julia samples $Tag" }
    & $exe "$File.fbx" "$Work/$Folder/reach" --reach | Tee-Object -FilePath "$Work/reach$Tag.log" | Select-Object -Last 1
    if ($LASTEXITCODE) { throw "Julia Reach $Tag" }
    & "$d/motion.ps1" -Work $Work -Model "$File.fbx" -Tag $Tag
    Invoke-3BPython arms @($Work,$Tag,$File,'--blender',$Blender,'--sculpture',$Sculpture)
    Invoke-3BScene $File cloth @($Work,$Tag)
    Invoke-3BScene $File denominator @($Work,$Tag)
    Invoke-3BScene $File zones @($Work,$Tag)
    if (!$SkipGallery) { Invoke-3BScene $File gallery @($Work,$Tag) }
}
$oldCache = $env:OPTIX_CACHE_PATH
$oldThreads = $env:OPENBLAS_NUM_THREADS
try {
    Write-Host "Work directory $Work"
    $env:OPTIX_CACHE_PATH = $Work
    $env:OPENBLAS_NUM_THREADS = '1'
    Copy-Item -LiteralPath 'deliverables/Detailed-3A/Detailed_3A.blend','deliverables/Detailed-3A/Detailed_3A.fbx' -Destination $Work
    Invoke-3BScene $src scene3b @('source',$Work)
    Invoke-3BProbe $src A baseline base
    Invoke-3BPython weights @($Work,'smooth','hip','hard','fit')
    Invoke-3BScene $src cloth @($Work,'A','smooth,hip,hard','legL','legR','step','stepR','mix_relaxed_legR')
    Invoke-3BScene $src scene3b @('build',$Work,$dest) | Tee-Object -FilePath "$Work/build.log"
    $new = "$dest/Detailed_3B"
    Invoke-3BScene $new scene3b @('export',$Work,$dest) | Tee-Object -FilePath "$Work/export.log"
    Invoke-3BProbe $new B final final
    if (!$SkipGallery) { Invoke-3BPython gallery @($Work,$dest) }
    Invoke-3BPython verify3b @($Work,$dest)
    Write-Host "Verified output $dest"
} finally {
    $env:OPTIX_CACHE_PATH = $oldCache
    $env:OPENBLAS_NUM_THREADS = $oldThreads
}
