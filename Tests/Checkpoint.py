"""Make a verified code and results checkpoint in QingLan. Exclude game saves and game assemblies."""
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED
from math import log
import csv, os

os.chdir(Path(__file__).resolve().parents[1])
def read(path):
    with open(path,encoding='utf-8-sig') as f:return list(csv.DictReader(f))
ell=read('Records/Capture/elliptical.csv')
saved=read('Records/Capture/saved.csv')
assert len(ell)==len(saved)==12
for row in ell:
    mass=8130+float(row['fuel_kg'])
    assert abs(log(48130/mass)*350*9.80665-float(row['total_mps']))<1e-5
    assert float(row['min_height_km'])>210 and float(row['worst_gap_km'])>0
for row in saved:
    assert abs(log(48130/(8130+float(row['propellant_left_kg'])))*350*9.80665-float(row['total_mps']))<1e-5
circle=read('Records/Mission/circle.csv')
assert len(circle)==len(read('Records/Mission/entry.csv'))==8
assert len(read('Records/Mission/sensitivity.csv'))==14
for row in circle:
    ref=next(s for s in saved if s['case']==row['route'])
    spent=float(ref['departure_mps'])
    assert abs(spent+sum(float(row[k]) for k in ('aim','lift','close'))-float(row['total']))<1e-4
    assert float(row['min_saving'])>0 and float(row['q'])<70 and float(row['g'])<8
    assert max(abs(float(row[k])) for k in ('err_pe','err_ap'))<100
    if float(row['beta']) not in (125,350,800):
        from math import exp
        assert abs(48130*exp(-spent/(350*9.80665))/float(row['beta'])-80)<1e-5
assert 'PASS 12 automated sequences' in Path('Records/Mission/pilot.log').read_text(encoding='utf-8-sig')
assert '3D 256 pass 0 fail' in Path('Records/Landing/inclined.log').read_text(encoding='utf-8-sig')
with ZipFile('QingLan-Transfer.zip') as f:
    assert f.testzip() is None and sum(not x.is_dir() for x in f.infolist())==6
    key=next(k for k in f.namelist() if k.endswith('QingLan.dll'))
    assert f.read(key)==Path('Build/QingLan.dll').read_bytes()
    for inside,disk in [('Transfer.md','Transfer.md'),('QingLan-README.md','README.md'),('QL-J5A.craft','Jool/QL-J5A.craft'),('QL-J5.craft','Jool/QL-J5.craft'),('QL-01.craft','Build/QL-01.craft')]:
        assert f.read(next(k for k in f.namelist() if k.endswith(inside)))==Path(disk).read_bytes()
files=[Path(s) for s in ['Build.ps1','PackageTransfer.ps1','README.md','Transfer.md','Build/FullRelease.log','Build/Autonomy.log','Build/Mission.log','Build/J5A.log','Jool/QL-J5A.craft','Records/MunFlight.csv','Records/本轮离线验收.md','Records/QL-01.csv','Records/Passive/routes.csv','Flyby/bodies.csv','Jool/QL-J5.craft','Build/QL-01.craft','QingLan-Transfer.zip']]
for folder in ['Source','Tests','Records/Capture','Records/Landing','Records/Ascent','Records/Dock','Records/Wing','Records/Entry','Records/Mission','Records/J5A']:
    files.extend(x for x in Path(folder).iterdir() if x.is_file() and x.suffix.lower() in {'.cs','.py','.log','.csv','.md','.ps1'})
for route in ['passive','direct']:
    passes=read('Records/J5A/'+route+'-0.30.csv')
    assert len(passes)==5
    for row in passes:
        assert abs(log(48130/(10710+float(row['leftKg'])))*350*9.80665-float(row['total']))<1e-5
    sweep=read('Records/J5A/'+route+'-sweep.csv')
    assert len(sweep)==30 and all(r['outcome']=='Captured' for r in sweep)
assert len([r for r in read('Records/J5A/moments.csv') if r['wheels']=='8' and r['held']=='1'])==8
name='Build/J5ACheckpoint.zip'
with ZipFile(name,'w',compression=ZIP_DEFLATED) as z:
    for x in sorted(files):z.write(x,x.as_posix())
with ZipFile(name) as z:
    assert z.testzip() is None and len(z.namelist())==len(files)
    for x in files:assert x.read_bytes()==z.read(x.as_posix())
print('24 mass and 8 circularization checks passed. Archived and verified',len(files),'files')
