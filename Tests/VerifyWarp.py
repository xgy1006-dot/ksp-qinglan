"""Cross-check captured KSP UT, clock, rate, panel state, engine and SFS. No game or plugin calls."""
from pathlib import Path
import re,zipfile,hashlib,sys
base=Path(sys.argv[1] if len(sys.argv)>1 else 'Records/Warp')
def read(path):return (base/path).read_text(encoding='utf-8-sig',errors='replace')
def load(stage):
    rows=[]
    for line in read(stage+'/track.log').splitlines():
        if ' sec=' not in line:continue
        d={k:float(v) for k,v in re.findall(r'(\w+)=(-?\d+(?:\.\d+)?)',line)}
        d.update(ut=float(line.split()[1]),label=line.split()[2],line=line)
        rows.append(d)
    return rows
def first(rows,label):return next(r for r in rows if r['label']==label)
def rate(row,index,speed):
    assert (row['index'],row['rate'])==(index,speed),row
    print(row['label'],int(row['index']),row['rate'],'alt_m',row['alt'],'remaining_s',row['remaining'])
old,new=load('Before'),load('After')
for rows in [old,new]:
    start=first(rows,'Auto')
    assert abs(start['remaining']-19544204.5)<.2 and 90100<start['pe']<start['ap']<90350
assert abs(first(old,'Auto')['ut']-first(new,'Auto')['ut'])<5
rate(first(old,'AutoEnd'),3,50)
rate(first(old,'ButtonEnd'),7,100000)
rate(first(old,'DirectEnd'),0,1)
rate(first(old,'WarpToEnd'),7,100000)
rate(first(new,'AutoEnd'),7,100000)
start=first(new,'Auto')
end=first(new,'handoff')
release=first(new,'release')
rate(end,0,1)
assert 0<end['remaining']<1 and 0<start['remaining']-(end['ut']-start['ut'])<1
assert release['callbacks']==release['throttle']==release['index']==0
assert 190<end['sec']-start['sec']<360
print('coast seconds',end['sec']-start['sec'],'game seconds',end['ut']-start['ut'],'old projected days',19544204.5/50/86400)
seq=[r for r in new if r['label'] in ('Auto','AutoEnd','coast')]
fast=[r for r in seq if r['rate']==100000]
observed=(fast[-1]['ut']-fast[0]['ut'])/(fast[-1]['sec']-fast[0]['sec'])
assert observed>60000
print('observed UT / wall at top',observed)
changes=[r for i,r in enumerate(seq) if not i or r['index']!=seq[i-1]['index']]
print('changes (index, remaining)',[(int(r['index']),r['remaining']) for r in changes])
assert [r['index'] for r in changes]==[0,7,6,5,4,3,2,1,0]
assert all(r['throttle']==0 and r['remaining']>0 for r in seq)
nodes=[r for r in new if r['label']=='node']
assert any(r['rate']==100000 for r in nodes)
normal=next(r for r in nodes if r['index']==0 and r['remaining']<60)
assert normal['remaining']>30
assert any(r['throttle']>0 and r['index']==0 and r['rate']==1 for r in nodes)
assert not any(r['throttle']>0 and r['rate']>1 for r in nodes)
done=first(new,'nodeEnd')
assert 'state=Completed' in done['line'] and done['index']==done['callbacks']==done['throttle']==0
print('node at normal speed before ignition (s)',normal['remaining'],done['line'])
rate(first(new,'DirectSettledEnd'),7,100000)
def fuel(path):
    s=read(path).split('\n\t\t\tname = QL-J5A\n',1)[1].split('\n\t\t}',1)[0]
    return .005*sum(float(x) for x in re.findall(r'name = (?:LiquidFuel|Oxidizer)\s+amount = ([\d.]+)',s))
used=fuel('park.sfs')-fuel('After/warp-final.sfs')
print('main propellant used kg',used*1000)
assert 0<used<.1
log=read("After/KSP.log").split("start 星际转移",1)[1]
assert ' fault ' not in log and ' Failed ' not in log
assert '[EXC ' not in log.split('Stopped 手动接管')[0]
for block in re.findall(r'(?m)^\[EXC .*(?:\n\t[^\n]*)*',log):
    print("WARNING node event exception",block.splitlines()[0],block.splitlines()[1].strip())
    assert "KSP.UI.Screens.AppUIInputPanel.RefreshUI" in block.splitlines()[1]
    assert "ManeuverTool.OnManeuverChanged" in block
    assert "AddManeuverNode" in block or "RemoveManeuverNode" in block
sfs=read('After/warp-final.sfs').split('name = QL-J5A\n',1)[1].split('\n\t\t}',1)[0]
a,e=[float(re.search(r"(?m)^\s*"+k+r" = ([^\n]+)",sfs)[1]) for k in ('SMA','ECC')]
assert 'sit = ORBITING' in sfs and 'REF = 1' in sfs
assert abs((a*(1-e)-600000)-done['pe'])<1 and abs((a*(1+e)-600000)-done['ap'])<1
print('SFS Kerbin Pe/Ap',a*(1-e)-600000,a*(1+e)-600000)
with zipfile.ZipFile('QingLan-Transfer.zip') as z:
    dll=z.read('GameData/QingLan/Plugins/QingLan.dll')
    assert dll==Path('Build/QingLan.dll').read_bytes()
    assert hashlib.sha256(dll).hexdigest().upper()==read("After/Installed.txt").split()[0]
print("PASS actual coast, downshifts, handoff, node burn, archive identity")
