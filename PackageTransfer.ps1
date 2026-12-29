# Build the release without installing it. Keep the original QL-01 archive intact.
[CmdletBinding()]
param([switch]$FullCapture)
$ErrorActionPreference='Stop'
& "$PSScriptRoot\Build.ps1" -FullCapture:$FullCapture | Tee-Object -FilePath "$PSScriptRoot\Records\TransferBuild.log"
$build=Join-Path $PSScriptRoot Build
$stage=Join-Path $build TransferPackage
$files=[ordered]@{
    'GameData/QingLan/Plugins/QingLan.dll'="$build\QingLan.dll"
    'Ships/VAB/QL-J5A.craft'="$PSScriptRoot\Jool\QL-J5A.craft"
    'Ships/VAB/QL-J5B.craft'="$PSScriptRoot\Jool\QL-J5B.craft"
    'Ships/VAB/QL-J5B-Orbit.craft'="$PSScriptRoot\Jool\QL-J5B-Orbit.craft"
    'Ships/VAB/QL-J5.craft'="$PSScriptRoot\Jool\QL-J5.craft"
    'Ships/SPH/QL-01.craft'="$build\QL-01.craft"
    'Transfer.md'="$PSScriptRoot\Transfer.md"
    'QingLan-README.md'="$PSScriptRoot\README.md"
}
foreach($pair in $files.GetEnumerator()){
    $out=Join-Path $stage $pair.Key
    New-Item -Path (Split-Path -Parent $out) -ItemType Directory -Force | Out-Null
    Copy-Item -LiteralPath $pair.Value -Destination $out -Force
}
if((Get-ChildItem -LiteralPath $stage -Recurse -Force -File).Count -ne $files.Count){throw 'Unexpected files in staging'}
$zip=Join-Path $PSScriptRoot QingLan-Transfer.zip
Compress-Archive -LiteralPath (Get-ChildItem -LiteralPath $stage).FullName -DestinationPath $zip -Force
$archive=[System.IO.Compression.ZipFile]::OpenRead($zip)
try{
    $seen=0
    foreach($entry in $archive.Entries){
        if(!$entry.Name){continue}
        $key=$entry.FullName.Replace('\','/')
        if(!$files.Contains($key)){throw "Unexpected entry $key"}
        $stream=$entry.Open()
        try{$actual=(Get-FileHash -InputStream $stream -Algorithm SHA256).Hash}
        finally{$stream.Dispose()}
        if($actual -ne (Get-FileHash -LiteralPath $files[$key] -Algorithm SHA256).Hash){throw "Hash mismatch $key"}
        Write-Output "Verified $key"
        $seen++
    }
    if($seen -ne $files.Count){throw 'Missing package files'}
}finally{$archive.Dispose()}
Get-FileHash -LiteralPath $zip -Algorithm SHA256
