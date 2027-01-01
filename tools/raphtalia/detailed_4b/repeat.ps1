param(
    [Parameter(Mandatory)][string]$Work,
    [switch]$Empty, [switch]$Render,
    [string]$Blender='C:\Program Files (x86)\Steam\steamapps\common\Blender\blender.exe'
)
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot/../../..").Path
$oldPath=$env:Path
function Invoke-Probe([string]$Name,[string]$File,[string[]]$Arguments) {
    Write-Host "Running $Name"
    & $File @Arguments | Out-File -Encoding utf8 "$workDir/$Name.log"
    if ($LASTEXITCODE) {
        Get-Content "$workDir/$Name.log" -Tail 15
        throw "$Name failed with exit code $LASTEXITCODE"
    }
}
Push-Location -LiteralPath $root
try {
    if(Test-Path -LiteralPath $Work) {throw 'Choose a fresh work directory'}
    $workDir=(New-Item -ItemType Directory -Path $Work).FullName
    $asset="$root/deliverables/Detailed-4A/Detailed_4A.fbx"
    if((Get-FileHash -LiteralPath $asset -Algorithm SHA256).Hash -ne '68ef24fe18207db61c375e17a3bbcd24148af530c0b6c97c94c04c9302be4022'){
        throw 'Expected Detailed 4A FBX'
    }
    $release="$root/build/vs-release"
    if (!(Get-Command cl.exe -ErrorAction SilentlyContinue)) {
        $installer=[Environment]::GetFolderPath('ProgramFilesX86')
        $vs=& "$installer\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
        Import-Module "$vs\Common7\Tools\Microsoft.VisualStudio.DevShell.dll"
        Enter-VsDevShell -VsInstallPath $vs -SkipAutomaticLocation -DevCmdArguments '-arch=x64 -host_arch=x64'
    }
    $cmake=(Select-String -Path "$release/CMakeCache.txt" -Pattern '^CMAKE_COMMAND:INTERNAL=').Line.Split('=',2)[1]
    $env:Path="$release/tools;$env:Path"
    # Rebuild all affected libraries. Leave the archived 2A executable alone.
    Invoke-Probe 'release' $cmake @('--build',$release,'--target','julia_embodiment','julia_model_import','julia_render','julia_events')
    & "$PSScriptRoot/build.ps1" -Work $workDir
    $run="$workDir/run"
    $audit="$run/audit"
    Invoke-Probe 'grip' "$workDir/grip.exe" @($asset,$run)
    New-Item -ItemType Directory $audit | Out-Null
    $restart=(Import-Csv "$run/frames.csv" | Where-Object cycle -eq '4' | Select-Object -First 1).frame
    foreach($group in 'control','free','frames','display'){
        $options=@($asset,"$run/$group.bin","$audit/${group}_surface.csv")
        if($group -eq 'control') { $options+='--export' }
        if($group -eq 'frames') { $options+=@('--restart',$restart) }
        if($group -in 'frames','free') { $options+=@('--pads','all') }
        Invoke-Probe "$group-surface" "$workDir/surface.exe" $options
    }
    if($Empty) {
        $emptyWork=(New-Item -ItemType Directory "$workDir/check4a").FullName
        & "$PSScriptRoot/../detailed_3v/build.ps1" -Work $emptyWork
        & "$PSScriptRoot/../detailed_4a/build.ps1" -Work $emptyWork
        Invoke-Probe 'relaxed' python @('-B','-c',"import zipfile,sys; zipfile.ZipFile('deliverables/Detailed-4A/Measurements.zip').extract('samples/relaxed.txt',sys.argv[1])",$emptyWork)
        Invoke-Probe 'cycles' "$emptyWork/trial.exe" @('deliverables/Detailed-3B/Detailed_3B.fbx',"$emptyWork/cyclesB",'cycles')
        Invoke-Probe 'hands' "$emptyWork/hands.exe" @($asset,"$emptyWork/final","$emptyWork/cyclesB")
    }
    Invoke-Probe 'check' python @('-B',"$PSScriptRoot/check.py",$workDir)
    Get-Content "$workDir/check.log"
    if($Render) {
        Invoke-Probe 'render' python @('-B',"$PSScriptRoot/view_report.py",$run,$audit,"$workDir/views","$workDir/report",'--blender',$Blender)
    }
    Write-Host "Results in $workDir/report"
} finally {
    Pop-Location
    $env:Path=$oldPath
}
