# Read public metadata only. No Unity startup or game writes.
$ErrorActionPreference='Stop'
$root = (Get-Item -LiteralPath $PSScriptRoot).Parent.Parent.FullName
$managed = Join-Path $root 'KSP_x64_Data\Managed'
[void][Reflection.Assembly]::LoadFrom("$managed\Mono.Cecil.dll")
$assembly = [Mono.Cecil.AssemblyDefinition]::ReadAssembly("$managed\Assembly-CSharp.dll")
$types=@{
    Orbit='^(GetOrbitalStateVectorsAtUT|getRelativePositionAtUT|getOrbitalVelocityAtUT|getPositionAtUT|UpdateFromStateVectors|FindClosestPoints|SolveClosestApproach|SolveSOI|GetOrbitalCurvatureAtTrueAnomaly|GetOrbitNormal|StartUT|EndUT|period|eccentricity|referenceBody|inclination|semiMajorAxis|PeA|ApA|patchEndTransition|nextPatch|activePatch|GetUTforTrueAnomaly|TrueAnomalyAtUT|epoch|meanAnomalyAtEpoch|LAN|argumentOfPeriapsis|GetRadiusAtUT|\.ctor)$'
    PatchedConicSolver='FlightPlan|AddManeuverNode|FindPatchContainingUT|maneuverNodes|^patches$|RemoveManeuverNode|patchesAhead|orbitPatches'
    PatchedConics='^(CheckEncounter|GetClosestApproach|EncountersBody|CalculatePatch)$'
    ManeuverNode='^(UT|DeltaV|GetBurnVector|OnGizmoUpdated|patch|nextPatch|RemoveSelf)$'
    Planetarium='^GetUniversalTime$'
    CelestialBody='^(gravParameter|Radius|sphereOfInfluence|atmosphereDepth|GetPressure|GetDensity|GetTemperature|getRFrmVel|position|orbit|GetWorldSurfacePosition|GetSpeedOfSound)$'
    FlightGlobals='^(ActiveVessel|VesselTarget|fetch|ready|getAtmDensity|getStaticPressure|GetHomeBody|GetUpAxis|getGeeForceAtPosition|SetVesselTarget|ship_tgtVelocity)$'
    Vessel='^(ctrlState|ReferenceTransform|referenceTransformId|OnFlyByWire|OnPreAutopilotUpdate|OnPostAutopilotUpdate|GetTotalMass|GetObtVelocity|GetSrfVelocity|obt_velocity|orbit|srf_velocity|srfSpeed|dynamicPressurekPa|atmDensity|mach|speedOfSound|upAxis|CoM|CoMD|CurrentCoM|angularVelocity|angularVelocityD|GetWorldPos3D|patchedConicSolver|mainBody|orbitalSpeed|loaded|packed|IsControllable|HoldPhysics|isActiveVessel|GetReferenceTransformPart|ActionGroups|parts|north|east|verticalSpeed|radarAltitude|altitude|staticPressurekPa|atmosphericTemperature|GetTransform|GetFwdVector|GetTarget|id|targetObject|GetOrbit|situation|LandedOrSplashed|isEVA|Splashed)$'
    Part='^(FindModuleImplementing|dragScalar|dragVectorDir|bodyLiftScalar|DragCubes|hasLiftModule|ShieldedFromAirstream|WCoM|CoMOffset|CoLOffset|CoPOffset|rb|Rigidbody|machNumber|dynamicPressurekPa|atmDensity|persistentId|transform)$'
    ModuleLiftingSurface='^(GetLiftVector|GetDragVector|SetupCoefficients|liftForce|dragForce|Qlift|Qdrag|deflectionLiftCoeff|liftDot|liftCurve|dragCurve|dragMachCurve|liftMachCurve|useInternalDragModel|liftScalar|dragScalar)$'
    ModuleControlSurface='^(deploy|deployAngle|deployInvert|mirrorDeploy|currentDeployAngle|authorityLimiter|ctrlSurfaceRange|ignorePitch|ignoreYaw|ignoreRoll|angleOfAttack|GetPotentialLift)$'
    ModuleEngines='^(EngineIgnited|finalThrust|thrustTransforms|thrustTransformMultipliers|realIsp|GetMaxThrust|thrustPercentage|flameout)$'
    DragCubeList='^(SetDrag|LiftForce|AreaDrag|DragCoeff|Area|DragVector|SetDragWeights|GetCubeAreaDir)$'
    ITargetable='.*'
    ModuleDockingNode='^(nodeTransform|nodeType|state|GetTransform|GetFwdVector|GetOrbit|GetObtVelocity|GetVessel|dockedPartUId|otherNode|acquireRange|captureRange|snapRotation|snapOffset|referenceAttachNode|dockingNodeTransformName|nodeTransformName|gendered|genderFemale|IsDocked|IsEnabled|IsDisabled|GetNodeTransform|IsReady|CanDock.*)$'
    FlightCtrlState='^(pitch|yaw|roll|mainThrottle|X|Y|Z|pitchTrim|rollTrim|yawTrim)$'
    ModuleRCS='^(thrusterTransforms|thrusterPower|rcsEnabled|thrusterForces|useZaxis|enableX|enableY|enableZ|enablePitch|enableYaw|enableRoll|thrustPercentage|realISP)$'
    ModuleRCSFX='^GetModuleDisplayName$'
    TimeWarp='^(fixedDeltaTime|CurrentRateIndex|CurrentRate)$'
    GameEvents='^(onVesselChange|onPartCouple|onPartUndock|onVesselWasModified|onVesselDestroy|onGameSceneLoadRequested|onVesselDocking|onVesselUnloaded|onVesselLoaded)$'
}
function ShortType($t) {
    $t.FullName.Replace('UnityEngine.','').Replace('System.Collections.Generic.','').Replace('System.','').Replace('Double','double').Replace('Single','float').Replace('Boolean','bool').Replace('UInt32','uint').Replace('Int32','int').Replace('Void','void').Replace('String','string').Replace('Int64','long').Replace('/','.').Replace('&','') -replace '`\d+',''
}
$lines=foreach($key in ($types.Keys|Sort-Object)){
    $type=$assembly.MainModule.GetType($key)
    if (!$type) {throw "No type $key"}
    $filter=$types[$key]
    foreach($f in $type.Fields){
        if($f.IsPublic -and $f.Name -cmatch $filter) {
            $prefix=if($f.IsStatic){'static '}else{''}
            if($f.IsInitOnly){$prefix+='readonly '}
            "$key|field|$prefix$(ShortType $f.FieldType) $($f.Name)"
        }
    }
    foreach($p in $type.Properties){
        if($p.Name -cmatch $filter -and ($p.GetMethod.IsPublic -or $p.SetMethod.IsPublic)) {
            $prefix=if($p.GetMethod.IsStatic -or $p.SetMethod.IsStatic){'static '}else{''}
            $access=if($p.GetMethod.IsPublic){'get; '}else{''}
            if ($p.SetMethod.IsPublic){$access+='set; '}
            "$key|property|$prefix$(ShortType $p.PropertyType) $($p.Name) { $access}"
        }
    }
    foreach($m in (@($type.Methods)+@($type.NestedTypes | Where-Object { $_.BaseType.FullName -eq "System.MulticastDelegate" } | ForEach-Object { $_.Methods | Where-Object Name -eq "Invoke" }))){
        $delegate=$m.DeclaringType -ne $type
        $field=if($delegate){$type.Fields | Where-Object {$_.FieldType.FullName -eq $m.DeclaringType.FullName -and $_.IsPublic -and $_.Name -cmatch $filter} }
        if($delegate -and !$field){continue}
        if(!$m.IsPublic -or (!$delegate -and $m.Name -cnotmatch $filter) -or $m.IsGetter -or $m.IsSetter){continue}
        $argsText=foreach($p in $m.Parameters){
            $ref=if($p.IsOut){'out '}elseif($p.ParameterType.IsByReference){'ref '}else{''}
            $opt=if($p.IsOptional){' /* optional */'}else{''}
            "$ref$(ShortType $p.ParameterType) $($p.Name)$opt"
        }
        $s=if($m.IsStatic){'static '}else{''}
        $s+=if($m.IsConstructor){$key}else{"$(ShortType $m.ReturnType) $($m.Name)"}
        if($m.HasGenericParameters){$s+='<'+($m.GenericParameters.Name -join ', ')+'>'}
        if($delegate){ "$key|delegate|$(ShortType $m.ReturnType) $($field.Name).Invoke($($argsText -join ', '))";continue }
        "$key|method|$s($($argsText -join ', '))"
    }
}
$lines | Set-Content -LiteralPath "$PSScriptRoot\API.txt" -Encoding utf8BOM
Write-Output "$($lines.Count) public signatures"


