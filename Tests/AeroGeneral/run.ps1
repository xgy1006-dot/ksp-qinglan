param([string]$Filter='', [switch]$Parity)
$ErrorActionPreference='Stop'
Push-Location (Join-Path $PSScriptRoot '..\..')
try{
    $out='Records\AeroCapture\General'
    New-Item -ItemType Directory -Force $out | Out-Null
    $files=@('TransferMath','FiniteBurn','PrecisionGuidance','CoastArc','EntryMath','AeroOrbit') | ForEach-Object {"Source\Math\$_.cs"}
    $files+=(Get-ChildItem Source\Math\AeroFeasibility*.cs).FullName
    $files+=@('Source\Profiles\J5Drag.cs','Source\Profiles\J5AirData.cs')
    $files+=(Get-ChildItem Tests\AeroGeneral\*.cs).FullName
    & "$env:WINDIR\Microsoft.NET\Framework64\v4.0.30319\csc.exe" /nologo /warnaserror /optimize+ /target:exe "/out:$out\Planner.exe" @files
    if($LASTEXITCODE){throw 'compile failed'}
    if($Parity){ & "$out\Planner.exe" Parity | Tee-Object "$out\parity.log" }
    elseif($Filter){ & "$out\Planner.exe" $Filter }
    else{ & "$out\Planner.exe" | Tee-Object "$out\run.log" }
    if($LASTEXITCODE){throw 'planner failed'}
}finally{Pop-Location}
