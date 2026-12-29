from pathlib import Path
import re,zipfile
src=Path('Source')
files={p.name:p.read_text(encoding='utf-8-sig') for p in src.rglob('*.cs')}
steps=set(re.findall(r'c\.Add<(\w+)>',files['Catalog.cs']))
assert len(steps)>0
panels={n:s for n,s in files.items() if 'partial class FlightPanel' in s}
old=r'\b(?:MissionFlight|TourFlight|ReturnPilot|LandingPilot|PadPilot|MoonPilot|DockPilot|OrbitExecutor|AeroPilot|Launch)\b'
types=r'\b(?:'+'|'.join(sorted(steps))+r')\b'
for name in ("TransferArcStep","SatelliteStep","AeroStep","NodeStep","StepSupport","SurfaceReturnStep"):
    assert "Lease.Coast(" in files[name+".cs"],name
for name,s in files.items():
    assert not re.search(r"GetAltitudeLimit|\.WarpTo\(",s),name
    if name!="Authority.cs":assert ".warpRates" not in s,name
    if name not in ('FlightDirector.cs','FlightDirector.Ksp.cs'):
        assert not re.search(r'OnFlyByWire|\.(Tick|Fly|Enter|Exit|Partner)\s*\(\s*(?:input|data)?\s*\)',s),name
    if name not in ('Authority.cs','FlightDirector.Ksp.cs'):
        assert not re.search(r'\.SetGroup\(|\.SetReferenceTransform\(|TimeWarp\.SetRate\(|\.gimbalLock\s*=(?!=)',s),name
    if name!='Catalog.cs':
        body=re.sub(r'class\s+'+types,'class',s)
        assert not re.search(types,body),name
    if name in panels:
        assert not re.search(r'\bnew\s+(?:BurnControl|Guidance|\w+Pilot|\w+Executor)\s*\(',s),name
    assert not re.search(r'class\s+'+old,s),name
assert not re.search(r'\.(?:Guide|Burn|Mode|ActiveTour|Pilot|Dock)\b',files['RuntimePanel.cs'])
for p in Path('Tests').glob('*.cs.txt'):
    assert not re.search(r'OnFlyByWire|OrbitExecutor|ReturnPilot',p.read_text(encoding='utf-8-sig')),p
for t in steps:assert any(re.search(r'class '+t+r'\b',s) for s in files.values()),t
print('PASS structural checks, %d registered steps, one callback owner, no nested step or panel controller'%len(steps))
before=Path('Records/Restructure/BeforeRestructure.zip')
if before.exists():
    with zipfile.ZipFile(before) as z:
        oldfiles={Path(n).name:z.read(n).decode('utf-8-sig') for n in z.namelist() if n.startswith('Source/') and n.endswith('.cs')}
    for desc,source in [('before',oldfiles),('after',files)]:
        ui='\n'.join(s for s in source.values() if 'partial class FlightPanel' in s)
        print(desc,'callback files',sum('OnFlyByWire' in s for s in source.values()),
              'legacy classes',len(set(re.findall(r'class\s+('+old+')',' '.join(source.values())))),
              'panel controller creations',len(re.findall(r'new\s+'+old+r'\s*\(',ui)),
              'panel drive calls',len(re.findall(r'(?<!director)\.(?:Tick|Fly|Begin|Halt|Stop)\(',ui)),
              'control write files',sum(bool(re.search(r'\.SetGroup\(|\.SetReferenceTransform\(|TimeWarp\.SetRate\(|\.gimbalLock\s*=(?!=)',s)) for s in source.values()))
