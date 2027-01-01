# Run from the checkout. Never save over the existing scenes or results.
param(
    [string]$Work = (Join-Path $env:TEMP ([guid]::NewGuid().ToString())),
    [string]$Sculpture = 'F:\Work\Raphtalia Model\Raphtalia_v9.blend',
    [string]$Blender = 'C:\Program Files (x86)\Steam\steamapps\common\Blender\blender.exe',
    [switch]$SkipGallery
)
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot/../../..").Path
$src=$PSScriptRoot
$exe="$root/build/vs-release/tools/julia_detailed_2a.exe"
$Work=(New-Item -ItemType Directory -Path $Work).FullName
Write-Host $Work
$previous=@($env:Path,$env:PYTHONDONTWRITEBYTECODE,$env:OPTIX_CACHE_PATH,$env:OPENBLAS_NUM_THREADS)
$env:Path="$root/build/vs-release/tools;$env:Path"
$env:PYTHONDONTWRITEBYTECODE='1'
$env:OPTIX_CACHE_PATH=$Work
$env:OPENBLAS_NUM_THREADS='1'
function Invoke-TrialProcess($program,$log,[string[]]$parameters) {
    & $program @parameters > "$Work/$log.log"
    if ($LASTEXITCODE) {
        Get-Content "$Work/$log.log" -Tail 18
        throw "$log failed"
    }
}
function Invoke-TrialPython($script,[string[]]$parameters) {
    & python "$src/$script.py" $Work @parameters
    if ($LASTEXITCODE) { throw "$script failed" }
}
function Invoke-TrialScene($scene,$script,$log,[string[]]$parameters) {
    $opts=@('-b','--factory-startup','-noaudio','--disable-autoexec','--python-exit-code','1','-t','4',$scene,
        '--python-expr','import sys; sys.dont_write_bytecode=True','-P',$script,'--')
    Push-Location -LiteralPath $Work
    try { Invoke-TrialProcess $Blender $log ($opts+$parameters) }
    finally { Pop-Location }
}
Push-Location -LiteralPath $root
try {
    Invoke-TrialPython inputs @()
    $scenes=@{A="$root/deliverables/Detailed-3A/Detailed_3A.blend";B="$root/deliverables/Detailed-3B/Detailed_3B.blend";T="$Work/patch.blend"}
    & "$src/build.ps1" -Work $Work
    Invoke-TrialScene $scenes.A "$src/../detailed_3b/scene3b.py" source @('source',$Work)
    Invoke-TrialScene "$root/deliverables/Detailed-2A/Detailed_2A.blend" "$src/../detailed_2b/prepare.py" masks @('extract',$Work,$Sculpture)
    foreach ($tag in 'A','B','T') {
        $scene=$scenes[$tag]
        if ($tag -eq 'T') {
            Copy-Item -LiteralPath $scenes.B -Destination "$Work/local-test.blend"
            Invoke-TrialScene "$Work/local-test.blend" "$src/patch.py" paint @($Work,'paint')
            Invoke-TrialScene $scene "$src/patch.py" export @($Work,'export')
        }
        $file=[IO.Path]::ChangeExtension($scene,'.fbx')
        Invoke-TrialProcess $exe "samples$tag" @($file,"$Work/samples$tag",'--samples')
        Invoke-TrialProcess $exe "reach$tag" @($file,"$Work/reach$tag",'--reach',"$Work/prior/arms/union.txt")
        if ($tag -eq 'A') {
            & "$src/../detailed_3b/motion.ps1" -Work $Work -Model $file -Tag A
        } else {
            Invoke-TrialProcess "$Work/motionA.exe" "motion$tag" @($file,"$Work/motion$tag")
        }
        Invoke-TrialProcess "$Work/trial.exe" "bends$tag" @($file,"$Work/bends$tag",'bends')
        Invoke-TrialScene $scene "$src/contacts.py" "contacts$tag" @($Work,$tag)
        Invoke-TrialProcess "$Work/trial.exe" "cycles$tag" @($file,"$Work/cycles$tag",'cycles')
        if ($tag -ne 'T') {
            $folder=if ($tag -eq 'A') {'baseline'} else {'final'}
            New-Item -ItemType Directory -Path "$Work/$folder/samples" | Out-Null
            Copy-Item "$Work/samples$tag/*.txt" "$Work/$folder/samples"
            Invoke-TrialScene $scene "$src/../detailed_3b/cloth.py" "old$tag" @($Work,$tag)
        }
        if ($tag -eq 'B') {
            Invoke-TrialPython frames @('cycles')
        }
    }
    foreach ($tag in 'A','B','T') {
        $file=[IO.Path]::ChangeExtension($scenes[$tag],'.fbx')
        Invoke-TrialProcess "$Work/trial.exe" "holdout$tag" @($file,"$Work/holdout$tag",'holdout')
    }
    Invoke-TrialPython frames @('holdout')
    Invoke-TrialPython refine @()
    Invoke-TrialPython variant @()
    Invoke-TrialScene $scenes.T "$src/variant.py" variant @($Work)
    $series=@('calmL','calmR','armL','armR','wristR','relaxR')
    foreach ($tag in 'A','B','T') {
        $scene=$scenes[$tag]
        if ($tag -ne 'A') {
            Invoke-TrialScene $scene "$src/reach_checks.py" "reach_checks$tag" @($Work,$tag)
        }
        Invoke-TrialScene $scene "$src/mesh.py" "base$tag" (@($Work,$tag,'base','control','shortL','shortR')+$series)
        Invoke-TrialScene $scene "$src/mesh.py" "extra$tag" (@($Work,$tag,'extra','shortR')+$series)
        Invoke-TrialScene $scene "$src/thigh.py" "thigh$tag" @($Work,$tag)
        if ($tag -ne 'T') { Invoke-TrialScene $scene "$src/folds.py" "folds$tag" @($Work,$tag) }
        if (!$SkipGallery) {
            $modes=if ($tag -eq 'T') {'trial'} else {'bends','steps','near','folds'}
            foreach ($mode in $modes) {
                Invoke-TrialScene $scene "$src/render.py" "render$mode$tag" @($Work,$tag,$mode)
            }
        }
    }
    Invoke-TrialPython report @("$Work/result")
    Write-Host "Verified results in $Work/result"
} finally {
    Pop-Location
    $env:Path,$env:PYTHONDONTWRITEBYTECODE,$env:OPTIX_CACHE_PATH,$env:OPENBLAS_NUM_THREADS=$previous
}
