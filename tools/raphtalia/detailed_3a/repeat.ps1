# Run in a Developer PowerShell (x64) at the Julia repository root.
param(
    [string]$Work = (Join-Path $env:TEMP ("Julia-3A-" + [guid]::NewGuid().ToString("N"))),
    [string]$Blender = 'C:\Program Files (x86)\Steam\steamapps\common\Blender\blender.exe',
    [string]$Sculpture = 'F:\Work\Raphtalia Model\Raphtalia_v9.blend',
    [switch]$SkipGallery
)
$ErrorActionPreference = 'Stop'
if (Test-Path -LiteralPath $Work) { throw 'Use a new output directory' }
$Work = (New-Item -ItemType Directory -Path $Work).FullName
Write-Host "Work directory $Work"
$d = $PSScriptRoot
$src = 'deliverables/Detailed-2B/Detailed_2B'
$dest = "$Work/Detailed-3A"
$exe = 'build/vs-release/tools/julia_detailed_2a.exe'
$flags = @('-b','--factory-startup','-noaudio','--disable-autoexec','--python-exit-code','1')
function Invoke-3AProbe([string]$Model, [string]$Directory, [string]$Log, [string[]]$Options) {
    & $exe $Model "$Work/$Directory" @Options | Tee-Object -FilePath "$Work/$Log.log" | Select-Object -Last 1
    if ($LASTEXITCODE) { throw "CPU probe failed $Directory" }
}
function Invoke-3AScene([string]$File, [string]$Script, [string[]]$Options) {
    & $Blender @flags $File -P $Script -- @Options
    if ($LASTEXITCODE) { throw "Blender failed $Script" }
}
function Invoke-3APython([string]$Script, [string[]]$Options) {
    & python -B "$d/$Script.py" @Options
    if ($LASTEXITCODE) { throw "Python failed $Script" }
}
$oldCache = $env:OPTIX_CACHE_PATH
$oldThreads = $env:OPENBLAS_NUM_THREADS
try {
    $env:OPTIX_CACHE_PATH = $Work
    $env:OPENBLAS_NUM_THREADS = '1'
    cmake --build --preset build-release --target julia_detailed_2a
    if ($LASTEXITCODE) { throw 'Build failed' }
    Invoke-3AProbe "$src.fbx" baseline/reach reachB @('--reach')
    Invoke-3AProbe "$src.fbx" baseline/samples base @('--samples')
    Invoke-3APython ticks @($Work)
    Invoke-3AScene 'deliverables/Detailed-2A/Detailed_2A.blend' "$d/../detailed_2b/prepare.py" @('extract',$Work,$Sculpture)
    Invoke-3AScene "$src.blend" "$d/model.py" @('source',$Work)
    Invoke-3APython sleeves @($Work)
    Invoke-3AScene "$src.blend" "$d/model.py" @('build',$Work,$dest)
    $new = "$dest/Detailed_3A"
    Invoke-3AScene "$new.blend" "$d/model.py" @('export',$Work,$dest)
    Invoke-3AProbe "$new.fbx" final/reach reach @('--reach')
    Invoke-3AProbe "$new.fbx" final/samples final @('--samples')
    foreach ($tag in 'B','C') {
        $model = if ($tag -eq 'B') { $src } else { $new }
        Invoke-3AProbe "$model.fbx" $tag $tag @('--reach',"$Work/ticks.txt")
        Invoke-3AProbe "$model.fbx" "dense$tag" "dense$tag" @('--reach',"$Work/dense.txt")
        foreach ($batch in '0','1') {
            Invoke-3AScene "$model.blend" "$d/audit.py" @($Work,$tag,$batch,'2')
        }
        Invoke-3AScene "$model.blend" "$d/dense.py" @($Work,$tag)
    }
    Invoke-3AScene "$src.blend" "$d/experiment.py" @($Work)
    Invoke-3APython verify @($Work,$dest,'--metrics','--dense')
    if (!$SkipGallery) {
        Invoke-3AScene "$src.blend" "$d/gallery.py" @($Work,'B')
        Invoke-3AScene "$new.blend" "$d/gallery.py" @($Work,'C')
        Invoke-3APython gallery @($Work,$dest)
    }
    Write-Host "Verified output $dest"
} finally {
    $env:OPTIX_CACHE_PATH = $oldCache
    $env:OPENBLAS_NUM_THREADS = $oldThreads
}
