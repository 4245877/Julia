param(
    [Parameter(Mandatory)][string]$Work,
    [string]$Blender='C:\Program Files (x86)\Steam\steamapps\common\Blender\blender.exe',
    [switch]$Rebuild, [switch]$Render, [switch]$Original
)
# Always write into a fresh directory. Leave the source, published and earlier runs untouched.
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot/../../..").Path
$tool=$PSScriptRoot
$oldPath=$env:PATH
$threads=$env:OPENBLAS_NUM_THREADS
$cache=$env:OPTIX_CACHE_PATH
$pycache=$env:PYTHONPYCACHEPREFIX
function Invoke-Stage([string]$Log, [string]$Command, [string[]]$Arguments) {
    Write-Host "Running $Log"
    & $Command @Arguments > "$run/$Log.log"
    if ($LASTEXITCODE) {
        Get-Content "$run/$Log.log" -Tail 25
        throw "$Log failed with code $LASTEXITCODE"
    }
}
function Invoke-Scene([string]$Log, [string]$Scene, [string]$Script, [string[]]$Params) {
    $flags=@('-b','--factory-startup','-noaudio','--disable-autoexec','--python-exit-code','1')
    if ($Scene) { $flags+=$Scene }
    Invoke-Stage $Log $Blender ($flags+@('-P',"$tool/$Script.py",'--')+$Params)
}
Push-Location -LiteralPath $root
try {
    if (Test-Path -LiteralPath $Work) { throw 'Choose an unused work directory' }
    $run=(New-Item -ItemType Directory -Path $Work).FullName
    $env:PATH="$root/build/vs-release/tools;$oldPath"
    $env:OPENBLAS_NUM_THREADS='1'
    $env:PYTHONPYCACHEPREFIX="$run/python"
    $env:OPTIX_CACHE_PATH=$run
    $B="$root/deliverables/Detailed-3B/Detailed_3B"
    $A="$root/deliverables/Detailed-4A/Detailed_4A"
    $check="$root/build/vs-release/tools/julia_detailed_2a.exe"
    Invoke-Stage 'input' python @("$tool/verify.py",$run)
    & "$tool/../detailed_3v/build.ps1" -Work $run
    & "$tool/build.ps1" -Work $run
    Invoke-Stage 'cycles' "$run/trial.exe" @("$B.fbx","$run/cyclesB",'cycles')
    Invoke-Stage 'samples' $check @("$B.fbx","$run/samples",'--samples')
    Invoke-Stage 'reach' $check @("$B.fbx","$run/reach",'--reach')
    Invoke-Stage 'training' "$run/hands.exe" @("$B.fbx","$run/stock",'--training')
    Invoke-Scene 'stock_bl' "$B.blend" 'surface' @("$run/stock")
    Invoke-Stage 'fit' python @("$tool/fit.py","$run/stock")
    $variants=[ordered]@{W='paint';tight='tight'}
    if ($Rebuild) {
        $variants['Detailed_4A']='split'
        $A="$run/Detailed_4A"
    }
    foreach ($v in $variants.Keys) {
        $dest="$run/$v.blend"
        Invoke-Scene "$v-save" "$B.blend" 'asset' @('save',"$run/stock",$variants[$v],$dest)
        Invoke-Scene "$v-export" $dest 'asset' @('export',"$run/stock",$variants[$v],$dest)
    }
    $scenes=[ordered]@{B=$B;W="$run/W";third="$run/tight";final=$A}
    foreach ($key in $scenes.Keys) {
        $path=$scenes[$key]
        $options=@("$path.fbx","$run/$key")
        if ($key -in @('final','third')) { $options+="$run/cyclesB" }
        Invoke-Stage $key "$run/hands.exe" $options
        Invoke-Scene "$key-surface" "$path.blend" 'surface' @("$run/$key")
    }
    New-Item -ItemType Directory "$run/clothingB" | Out-Null
    Get-ChildItem "$run/final" -Filter *.txt | Where-Object { $_.Name -match '^(static|relaxR|wristR)' } | Copy-Item -Destination "$run/clothingB"
    Invoke-Scene 'clothB' "$B.blend" 'surface' @("$run/clothingB")
    Invoke-Scene 'dense' '' 'dense' @("$run/final")
    Invoke-Stage 'measure' python @("$tool/measure.py",$run,'B','W','final')
    Invoke-Stage 'centers' python @("$tool/centers.py",$run)
    Invoke-Stage 'verify' python @("$tool/verify.py",$run,'final',"$A.fbx")
    Get-Content "$run/verify.log"
    if ($Original) {
        foreach ($case in 'hand_calibration','body_interaction','body_spatial','ready_sphere','ready_cube') {
            Invoke-Stage $case "$root/build/vs-release/tests/julia_test_$case.exe" @("$run/original/$case")
            Add-Content -Encoding ASCII "$run/tests.log" "$case 0"
        }
    }
    if ($Render) {
        $out="$run/report"
        $images="$out/Views"
        foreach ($spec in 'B B base','B B calibrated','W W calibrated','A final hands','C final cloth','L final left','C final defect','D third defect') {
            $tag,$folder,$mode=$spec.Split(' ')
            Invoke-Scene "$tag-$mode" "$($scenes[$folder]).blend" 'render' @($run,"$run/$folder",$images,$tag,$mode)
        }
        Invoke-Stage 'report' python @("$tool/publish.py",$run,$out,$A)
    }
    Write-Host "Results in $run"
} finally {
    $env:PATH=$oldPath
    $env:OPENBLAS_NUM_THREADS=$threads
    $env:OPTIX_CACHE_PATH=$cache
    $env:PYTHONPYCACHEPREFIX=$pycache
    Pop-Location
}
