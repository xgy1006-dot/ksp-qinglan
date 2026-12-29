$ErrorActionPreference='Stop'
$game=(Get-Item -LiteralPath $PSScriptRoot).Parent.Parent.FullName
$managed=Join-Path $game 'KSP_x64_Data\Managed'
$cs=Join-Path $env:windir 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
$refs=@('Assembly-CSharp','Assembly-CSharp-firstpass','UnityEngine','UnityEngine.CoreModule','UnityEngine.PhysicsModule','UnityEngine.UI','UnityEngine.UIModule') |
    ForEach-Object { "/r:$managed\$_.dll" }
$tmp=Join-Path $env:TEMP ('QingLanManual-'+[guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $tmp | Out-Null
& $cs /nologo /warnaserror /target:library "/out:$tmp\Examples.dll" @refs "$PSScriptRoot\MathCore.cs" "$PSScriptRoot\ReadOnly.cs"
if ($LASTEXITCODE) {throw 'KSP API example compile failed'}
Write-Output 'KSP reference compile passed'
& $cs /nologo /warnaserror "/out:$tmp\Checks.exe" "$PSScriptRoot\MathCore.cs" "$PSScriptRoot\Checks.cs"
if ($LASTEXITCODE) {throw 'Math compile failed'}
& "$tmp\Checks.exe"
if ($LASTEXITCODE) {throw 'Checks failed'}
Remove-Item -LiteralPath "$tmp\Examples.dll","$tmp\Checks.exe"
Remove-Item -LiteralPath $tmp

