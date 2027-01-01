param(
    [Parameter(Mandatory)][string]$Work,
    [switch]$Render,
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
    if ($Render -and (Get-FileHash "$root/deliverables/Detailed-4A/Detailed_4A.blend").Hash -ne '9c312116f8190e5e8ab640e7e99db1042c082ea514c4a232a32a806f55966508') {
        throw 'Expected Detailed 4A Blender scene'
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
    foreach($group in 'free','no_support','frames','display'){
        $options=@($asset,"$run/$group.bin","$audit/${group}_surface.csv",'--pads','all')
        if($group -eq 'free') { $options+='--export' }
        if($group -eq 'frames') { $options+=@('--restart',$restart) }
        if($group -eq 'display') {
            $last='1'
            foreach($row in (Import-Csv "$run/display.csv")){
                if($row.cycle -ne $last){$options+=@('--restart',$row.frame); $last=$row.cycle}
            }
        }
        Invoke-Probe "$group-surface" "$workDir/surface.exe" $options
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
