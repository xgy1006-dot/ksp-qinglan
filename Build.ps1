[CmdletBinding()]
param([switch]$Install,[switch]$FullCapture)
$ErrorActionPreference = 'Stop'
$game = Split-Path -Parent $PSScriptRoot
$managed = Join-Path $game 'KSP_x64_Data\Managed'
$compiler = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
$refs = @('Assembly-CSharp','Assembly-CSharp-firstpass','UnityEngine','UnityEngine.CoreModule',
    'UnityEngine.IMGUIModule','UnityEngine.InputLegacyModule','UnityEngine.PhysicsModule',
    'UnityEngine.TextRenderingModule','UnityEngine.ScreenCaptureModule','UnityEngine.UI','UnityEngine.UIModule') |
    ForEach-Object { "/r:$managed\$_.dll" }
$build = Join-Path $PSScriptRoot 'Build'
New-Item -ItemType Directory -Path $build -Force | Out-Null
$sources = (Get-ChildItem -LiteralPath "$PSScriptRoot\Source" -Filter '*.cs' -Recurse).FullName
& $compiler /nologo /warnaserror /optimize+ /target:library "/out:$build\QingLan.dll" @refs @sources
if ($LASTEXITCODE) {throw 'Plugin compilation failed'}
& $compiler /nologo /warnaserror /target:exe "/out:$build\Checks.exe" "$PSScriptRoot\Source\Math\Guidance.cs" "$PSScriptRoot\Tests\Checks.cs"
if ($LASTEXITCODE) {throw 'Check compilation failed'}
& "$build\Checks.exe"
if ($LASTEXITCODE) {throw 'Checks failed'}
& $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\TransferChecks.exe" "$PSScriptRoot\Source\Math\TransferMath.cs" "$PSScriptRoot\Tests\TransferChecks.cs"
if ($LASTEXITCODE) {throw 'Transfer checks compilation failed'}
& "$build\TransferChecks.exe"
if ($LASTEXITCODE) {throw 'Transfer checks failed'}
& $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\BurnChecks.exe" "$PSScriptRoot\Source\Math\TransferMath.cs" "$PSScriptRoot\Source\Math\FiniteBurn.cs" "$PSScriptRoot\Source\Math\PrecisionGuidance.cs" "$PSScriptRoot\Tests\BurnChecks.cs"
if ($LASTEXITCODE) {throw 'Burn checks compilation failed'}
& "$build\BurnChecks.exe"
if ($LASTEXITCODE) {throw 'Burn checks failed'}
& $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\LayoutChecks.exe" @refs "$PSScriptRoot\Source\UI\ScreenLayout.cs" "$PSScriptRoot\Tests\LayoutChecks.cs"
if ($LASTEXITCODE) {throw 'Layout checks compilation failed'}
& "$build\LayoutChecks.exe" $managed
if ($LASTEXITCODE) {throw 'Layout checks failed'}
& $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\AssistChecks.exe" "$PSScriptRoot\Source\Math\TransferMath.cs" "$PSScriptRoot\Source\Math\Assist.cs" "$PSScriptRoot\Source\Math\Passive.cs" "$PSScriptRoot\Source\Math\MoonCapture.cs" "$PSScriptRoot\Source\Math\CoastArc.cs" "$PSScriptRoot\Source\Math\SplitDeparture.cs" "$PSScriptRoot\Source\Math\DeparturePlan.cs" "$PSScriptRoot\Source\Math\FiniteBurn.cs" "$PSScriptRoot\Tests\AssistChecks.cs"
if ($LASTEXITCODE) {throw 'Assist checks compilation failed'}
& "$build\AssistChecks.exe" "$PSScriptRoot\Flyby\bodies.csv"
if ($LASTEXITCODE) {throw 'Assist checks failed'}
& $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\ContinuousChecks.exe" "$PSScriptRoot\Source\Math\TransferMath.cs" "$PSScriptRoot\Source\Math\Assist.cs" "$PSScriptRoot\Source\Math\Passive.cs" "$PSScriptRoot\Source\Math\MoonCapture.cs" "$PSScriptRoot\Source\Math\CoastArc.cs" "$PSScriptRoot\Source\Math\SplitDeparture.cs" "$PSScriptRoot\Source\Math\DeparturePlan.cs" "$PSScriptRoot\Source\Math\FiniteBurn.cs" "$PSScriptRoot\Tests\ContinuousChecks.cs"
if ($LASTEXITCODE) {throw 'Continuous assist checks compilation failed'}
New-Item -Force -ItemType Directory "$PSScriptRoot\Records\Passive" | Out-Null
& "$build\ContinuousChecks.exe" "$PSScriptRoot\Flyby\bodies.csv" "$PSScriptRoot\Records\Passive\routes.csv" "$PSScriptRoot\Records\Capture\moons.csv"
if ($LASTEXITCODE) {throw 'Continuous assist checks failed'}
$shared=@('TransferMath','FiniteBurn','CoastArc','Assist','Passive','MoonCapture','SplitDeparture','DeparturePlan','Retarget','NavRecord') |
    ForEach-Object { "$PSScriptRoot\Source\Math\$_.cs" }
Push-Location $PSScriptRoot
try {
    python -B -X utf8 Tests\StructureChecks.py
    if ($LASTEXITCODE) {throw 'Structural checks failed'}
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\DirectorChecks.exe" 'Source\Engine\FlightDirector.cs' 'Source\Engine\CoastWarp.cs' 'Source\Engine\FlightDirector.Ksp.cs' 'Source\Engine\Authority.cs' 'Tests\DirectorChecks.cs'
    if ($LASTEXITCODE) {throw 'Director tests compilation failed'}
    & "$build\DirectorChecks.exe"
    if ($LASTEXITCODE) {throw 'Director checks failed'}
    & $compiler /nologo /warnaserror /optimize+ /target:exe /main:SessionChecks "/out:$build\SessionChecks.exe" 'Source\Engine\FlightDirector.cs' 'Source\Engine\CoastWarp.cs' 'Source\Engine\FlightDirector.Ksp.cs' 'Source\Engine\Authority.cs' 'Tests\DirectorChecks.cs' 'Source\Diagnostics\FlightRecord.cs' 'Source\Diagnostics\SessionFiles.cs' 'Source\Diagnostics\SessionWriter.cs' 'Tests\SessionChecks.cs'
    if ($LASTEXITCODE) {throw 'Session checks compilation failed'}
    & "$build\SessionChecks.exe"
    if ($LASTEXITCODE) {throw 'Session checks failed'}
    New-Item -ItemType Directory -Force 'Records\Capture','Records\Dock','Records\Ascent','Records\Landing','Records\Wing','Records\Entry','Records\Mission','Records\Analysis' | Out-Null
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\EntryChecks.exe" 'Source\Math\TransferMath.cs' 'Source\Math\EntryMath.cs' 'Tests\EntryChecks.cs'
    if ($LASTEXITCODE) {throw 'Entry checks compilation failed'}
    & "$build\EntryChecks.exe" | Tee-Object Records\Entry\checks.log
    if ($LASTEXITCODE) {throw 'Entry checks failed'}
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\WingChecks.exe" 'Source\Math\Guidance.cs' 'Source\Math\WingControl.cs' 'Tests\WingChecks.cs'
    if ($LASTEXITCODE) {throw 'Wing checks compilation failed'}
    & "$build\WingChecks.exe" | Tee-Object Records\Wing\checks.log
    if ($LASTEXITCODE) {throw 'Wing checks failed'}
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\LandingChecks.exe" 'Source\Math\TransferMath.cs' 'Source\Math\LandingMath.cs' 'Tests\LandingChecks.cs'
    if ($LASTEXITCODE) {throw 'Landing checks compilation failed'}
    & "$build\LandingChecks.exe" | Tee-Object Records\Landing\trials.log
    if ($LASTEXITCODE) {throw 'Landing checks failed'}
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\ApproachChecks.exe" 'Source\Math\TransferMath.cs' 'Source\Math\CoastArc.cs' 'Source\Math\LandingMath.cs' 'Source\Math\ApproachMath.cs' 'Tests\ApproachChecks.cs'
    if ($LASTEXITCODE) {throw 'Approach checks compilation failed'}
    & "$build\ApproachChecks.exe" | Tee-Object Records\Landing\approach.log
    if ($LASTEXITCODE) {throw 'Approach checks failed'}
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\LandingRouteChecks.exe" 'Source\Math\TransferMath.cs' 'Source\Math\CoastArc.cs' 'Source\Math\FiniteBurn.cs' 'Source\Math\ApproachMath.cs' 'Source\Math\LandingMath.cs' 'Source\Math\LandingRoute.cs' 'Tests\LandingRouteChecks.cs'
    if ($LASTEXITCODE) {throw 'Landing route checks compilation failed'}
    & "$build\LandingRouteChecks.exe" | Tee-Object Records\Landing\route.log
    if ($LASTEXITCODE) {throw 'Landing route checks failed'}
    $ground=@('TransferMath','CoastArc','FiniteBurn','ApproachMath','LandingMath','LandingRoute') |
        ForEach-Object { "Source\Math\$_.cs" }
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\InclinedLandingChecks.exe" @ground 'Tests\InclinedLandingChecks.cs'
    if ($LASTEXITCODE) {throw 'Inclined landing compilation failed'}
    & "$build\InclinedLandingChecks.exe" | Tee-Object Records\Landing\inclined.log
    if ($LASTEXITCODE) {throw 'Inclined landing failed'}
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\MissionChecks.exe" @ground 'Source\Math\PrecisionGuidance.cs' 'Source\Planning\MissionBook.cs' 'Source\Math\EntryMath.cs' 'Source\Math\AeroOrbit.cs' 'Tests\MissionChecks.cs'
    if ($LASTEXITCODE) {throw 'Mission checks compilation failed'}
    & "$build\MissionChecks.exe" | Tee-Object Records\Mission\checks.log
    if ($LASTEXITCODE) {throw 'Mission checks failed'}
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\AeroPilotChecks.exe" 'Source\Math\TransferMath.cs' 'Source\Math\CoastArc.cs' 'Source\Math\EntryMath.cs' 'Source\Math\AeroOrbit.cs' 'Source\Math\FiniteBurn.cs' 'Source\Math\PrecisionGuidance.cs' 'Source\Profiles\J5Drag.cs' 'Source\Profiles\J5AirData.cs' 'Source\Math\RepeatPass.cs' 'Source\Steps\AeroStep.cs' 'Source\Steps\BrakeTrial.cs' 'Source\Engine\FlightDirector.cs' 'Source\Engine\CoastWarp.cs' 'Source\Capabilities\OrbitBounds.cs' 'Tests\ReplayHost.cs' 'Tests\AeroPilotChecks.cs'
    if ($LASTEXITCODE) {throw 'Aero pilot adapter compilation failed'}
    & "$build\AeroPilotChecks.exe" | Tee-Object Records\Mission\pilot.log
    if ($LASTEXITCODE) {throw 'Aero pilot sequences failed'}
    & $compiler /nologo /warnaserror /optimize+ /target:exe /main:BrakeChecks "/out:$build\BrakeChecks.exe" 'Source\Math\TransferMath.cs' 'Source\Math\CoastArc.cs' 'Source\Math\EntryMath.cs' 'Source\Math\AeroOrbit.cs' 'Source\Math\FiniteBurn.cs' 'Source\Math\PrecisionGuidance.cs' 'Source\Profiles\J5Drag.cs' 'Source\Profiles\J5AirData.cs' 'Source\Math\RepeatPass.cs' 'Source\Steps\AeroStep.cs' 'Source\Steps\BrakeTrial.cs' 'Source\Engine\FlightDirector.cs' 'Source\Engine\CoastWarp.cs' 'Source\Capabilities\OrbitBounds.cs' 'Tests\ReplayHost.cs' 'Tests\AeroPilotChecks.cs' 'Tests\BrakeChecks.cs'
    if ($LASTEXITCODE) {throw 'Brake trial compilation failed'}
    & "$build\BrakeChecks.exe" | Tee-Object Records\Mission\brake.log
    if ($LASTEXITCODE) {throw 'Bound brake sequences failed'}
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\ThermalChecks.exe" 'Tests\ThermalStream.cs' 'Tests\ThermalChecks.cs'
    if ($LASTEXITCODE) {throw 'Thermal writer compilation failed'}
    python -B Tests\VerifyThermal.py --selftest "$build\ThermalChecks.exe" | Tee-Object Records\Mission\thermal.log
    if ($LASTEXITCODE) {throw 'Thermal writer checks failed'}
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\J5Checks.exe" 'Source\Math\TransferMath.cs' 'Source\Math\CoastArc.cs' 'Source\Math\EntryMath.cs' 'Source\Math\AeroOrbit.cs' 'Source\Math\PrecisionGuidance.cs' 'Source\Math\FiniteBurn.cs' 'Source\Math\LaunchStack.cs' 'Source\Math\AscentMath.cs' 'Source\Profiles\J5Drag.cs' 'Source\Profiles\J5AirData.cs' 'Source\Math\RepeatPass.cs' 'Tests\J5Checks.cs'
    if ($LASTEXITCODE) {throw 'J5A checks compilation failed'}
    & "$build\J5Checks.exe" | Tee-Object Records\J5A\results.log
    if ($LASTEXITCODE) {throw 'J5A checks failed'}
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\DockChecks.exe" 'Source\Math\TransferMath.cs' 'Source\Math\DockGuidance.cs' 'Source\Math\DockTurn.cs' 'Source\Math\RcsAllocator.cs' 'Tests\DockChecks.cs'
    if ($LASTEXITCODE) {throw 'Dock checks compilation failed'}
    & "$build\DockChecks.exe" | Tee-Object Records\Dock\replay.log
    if ($LASTEXITCODE) {throw 'Dock checks failed'}
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\PartnerChecks.exe" 'Source\Math\TransferMath.cs' 'Source\Math\DockGuidance.cs' 'Source\Math\DockTurn.cs' 'Tests\PartnerChecks.cs'
    if ($LASTEXITCODE) {throw 'Partner checks compilation failed'}
    & "$build\PartnerChecks.exe" | Tee-Object Records\Dock\partner.log
    if ($LASTEXITCODE) {throw 'Partner checks failed'}
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\VehicleChecks.exe" 'Source\Math\TransferMath.cs' 'Source\Math\FiniteBurn.cs' 'Source\Capabilities\VehicleModel.cs' 'Tests\VehicleChecks.cs'
    if ($LASTEXITCODE) {throw 'Vehicle analysis checks compilation failed'}
    & "$build\VehicleChecks.exe" | Tee-Object Records\Analysis\checks.log
    if ($LASTEXITCODE) {throw 'Vehicle analysis checks failed'}
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\RendezvousChecks.exe" 'Source\Math\TransferMath.cs' 'Source\Math\FiniteBurn.cs' 'Source\Math\CoastArc.cs' 'Source\Math\RendezvousGuard.cs' 'Tests\RendezvousChecks.cs'
    if ($LASTEXITCODE) {throw 'Rendezvous checks compilation failed'}
    & "$build\RendezvousChecks.exe" | Tee-Object Records\Dock\rendezvous.log
    if ($LASTEXITCODE) {throw 'Rendezvous checks failed'}
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\ReturnChecks.exe" 'Source\Math\TransferMath.cs' 'Source\Math\FiniteBurn.cs' 'Source\Math\CoastArc.cs' 'Source\Math\ReturnWindow.cs' 'Tests\ReturnChecks.cs'
    if ($LASTEXITCODE) {throw 'Return checks compilation failed'}
    & "$build\ReturnChecks.exe" | Tee-Object Records\Return\checks.log
    if ($LASTEXITCODE) {throw 'Return checks failed'}
    & $compiler /nologo /warnaserror /optimize+ /define:STATION_REPLAY "/out:$build\StationChecks.exe" Source\Engine\FlightDirector.cs Source\Engine\Catalog.cs Source\Math\TransferMath.cs Source\Math\FiniteBurn.cs Source\Capabilities\VehicleModel.cs Source\Math\RcsAllocator.cs Source\Math\DockGuidance.cs Source\Math\StationRoute.cs Source\Steps\StationSteps.cs Tests\StationChecks.cs Tests\StationReference.cs Tests\StationFaults.cs
    if ($LASTEXITCODE) {throw 'Station checks compilation failed'}
    New-Item -ItemType Directory -Force 'Records\LaunchDock\Phase1' | Out-Null
    & "$build\StationChecks.exe" | Tee-Object Records\LaunchDock\Phase1\checks.log | Where-Object {$_ -match '^(PASS|FAIL|passed)'}
    if ($LASTEXITCODE) {throw 'Surface to station checks failed'}
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\AscentChecks.exe" 'Source\Math\TransferMath.cs' 'Source\Math\FiniteBurn.cs' 'Source\Math\PrecisionGuidance.cs' 'Source\Math\CoastArc.cs' 'Source\Math\LaunchStack.cs' 'Source\Math\AscentMath.cs' 'Tests\AscentChecks.cs'
    if ($LASTEXITCODE) {throw 'Ascent checks compilation failed'}
    & "$build\AscentChecks.exe" | Tee-Object Records\Ascent\checks.log
    if ($LASTEXITCODE) {throw 'Ascent checks failed'}
    $climbFiles = 'TransferMath','FiniteBurn','PrecisionGuidance','CoastArc','LaunchStack','AscentMath','ClimbCurves','ClimbDrag','ClimbModel','ClimbOptimizer' |
        ForEach-Object { "Source\Math\$_.cs" }
    & $compiler /nologo /warnaserror /optimize+ /main:ClimbChecks "/out:$build\ClimbChecks.exe" @climbFiles Tests\AscentChecks.cs Tests\ClimbChecks.cs
    if ($LASTEXITCODE) {throw 'Optimized climb compilation failed'}
    New-Item -ItemType Directory -Force 'Records\AscentGeneral' | Out-Null
    & "$build\ClimbChecks.exe" | Set-Content -Encoding UTF8 'Records\AscentGeneral\grid.csv'
    if ($LASTEXITCODE) {throw 'Optimized climb checks failed'}
    Write-Host 'PASS ClimbChecks: 18 ascents + 72 corners'
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\DepartureChecks.exe" @shared 'Tests\DepartureChecks.cs'
    if ($LASTEXITCODE) {throw 'Departure checks compilation failed'}
    & "$build\DepartureChecks.exe" | Tee-Object Records\Capture\departure.log
    if ($LASTEXITCODE) {throw 'Departure checks failed'}
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\PerigeeChecks.exe" @shared 'Tests\PerigeeChecks.cs'
    if ($LASTEXITCODE) {throw 'Perigee compilation failed'}
    & "$build\PerigeeChecks.exe" | Tee-Object Records\Perigee\Checks.txt
    if ($LASTEXITCODE) {throw 'Perigee checks failed'}
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\CaptureChecks.exe" @shared 'Tests\CaptureChecks.cs' 'Tests\NavigationChecks.cs'
    if ($LASTEXITCODE) {throw 'Moon capture checks compilation failed'}
    New-Item -ItemType Directory -Force 'Records\Satellite' | Out-Null
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\MoonSearchChecks.exe" @shared 'Source\Planning\MoonSearch.cs' 'Source\Math\EntryMath.cs' 'Source\Math\AeroOrbit.cs' 'Source\Math\PrecisionGuidance.cs' 'Source\Profiles\J5AirData.cs' 'Source\Profiles\J5Drag.cs' 'Tests\MoonSearchChecks.cs'
    if ($LASTEXITCODE) {throw 'Joint moon transfer check compilation failed'}
    & "$build\MoonSearchChecks.exe" | Tee-Object Records\Satellite\checks.log
    if ($LASTEXITCODE) {throw 'Joint moon transfer checks failed'}
    & $compiler /nologo /warnaserror /optimize+ /target:exe /main:MoonPilotChecks "/out:$build\MoonPilotChecks.exe" @shared 'Source\Planning\MoonSearch.cs' 'Source\Math\EntryMath.cs' 'Source\Math\AeroOrbit.cs' 'Source\Math\PrecisionGuidance.cs' 'Source\Profiles\J5AirData.cs' 'Source\Profiles\J5Drag.cs' 'Source\Steps\SatelliteStep.cs' /define:SATELLITE 'Source\Steps\AeroStep.cs' 'Source\Steps\BrakeTrial.cs' 'Source\Engine\FlightDirector.cs' 'Source\Engine\CoastWarp.cs' 'Source\Capabilities\OrbitBounds.cs' 'Tests\ReplayHost.cs' 'Source\Math\RepeatPass.cs' 'Source\Math\EllipseBurn.cs' 'Tests\MoonSearchChecks.cs' 'Tests\MoonPilotChecks.cs'
    if ($LASTEXITCODE) {throw 'Moon flight adapter compilation failed'}
    & "$build\MoonPilotChecks.exe" trace | Tee-Object Records\Satellite\trace.log | Where-Object {$_ -notmatch '^\[QL'} | Tee-Object Records\Satellite\pilot.log
    if ($LASTEXITCODE) {throw 'Moon flight handover failed'}
    if ($FullCapture) {
        python -B -u Tests\WingFit.py | Tee-Object Records\Wing\fit.log
        if ($LASTEXITCODE) {throw 'Wing response fit failed'}
        python -B -u Tests\EntryReplay.py | Tee-Object Records\Entry\replay.log
        if ($LASTEXITCODE) {throw 'Independent entry integration failed'}
        python -B -u Tests\MissionEntry.py | Tee-Object Records\Mission\validation.log
        if ($LASTEXITCODE) {throw 'Mission replay failed'}
        python -B -u Tests\J5Replay.py | Tee-Object Records\J5A\replay.log
        if ($LASTEXITCODE) {throw 'J5A independent replay failed'}
        python -B -u Tests\AscentReplay.py | Tee-Object Records\Ascent\replay.log
        if ($LASTEXITCODE) {throw 'QL-J5 ascent replay failed'}
        python -B -u Tests\MoonStates.py
        if ($LASTEXITCODE) {throw 'Stock snapshot checks failed'}
        & "$build\CaptureChecks.exe" 1100 | Tee-Object Records\Capture\search.log
        if ($LASTEXITCODE) {throw 'Extended moon search failed'}
        python -B -u Tests\CaptureComparison.py | Tee-Object Records\Capture\verify.log
        if ($LASTEXITCODE) {throw 'Independent integration failed'}
        python -B -u Tests\CaptureComparison.py --saved | Tee-Object Records\Capture\saved.log
        if ($LASTEXITCODE) {throw 'Saved orbit comparison failed'}
        python -B -u Tests\BoundCapture.py | Tee-Object Records\Capture\elliptical.log
        if ($LASTEXITCODE) {throw 'Reference ellipse checks failed'}
    } else {
        & "$build\CaptureChecks.exe" 120 smoke
        if ($LASTEXITCODE) {throw 'Moon capture checks failed'}
    }
    & $compiler /nologo /warnaserror /optimize+ /target:exe "/out:$build\EllipseChecks.exe" 'Source\Math\TransferMath.cs' 'Source\Math\CoastArc.cs' 'Source\Math\FiniteBurn.cs' 'Source\Math\PrecisionGuidance.cs' 'Source\Math\EllipseBurn.cs' 'Tests\EllipseChecks.cs'
    if ($LASTEXITCODE) {throw 'Ellipse checks compilation failed'}
    & "$build\EllipseChecks.exe" | Tee-Object Records\Capture\ellipse-control.log
    if ($LASTEXITCODE) {throw 'Ellipse checks failed'}
} finally {Pop-Location}
if ($Install) {
    $destination=Join-Path $game 'GameData\QingLan\Plugins'
    New-Item -ItemType Directory -Force -Path $destination | Out-Null
    Copy-Item -LiteralPath "$build\QingLan.dll" -Destination $destination -Force
    Write-Output "Installed $destination\QingLan.dll"
}
