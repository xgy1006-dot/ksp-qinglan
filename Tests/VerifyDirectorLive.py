"""Run with the evidence folder as the only argument. No plugin imports."""
import math,re,sys,hashlib
from pathlib import Path
root=Path(sys.argv[1])
def read(name):return (root/name).read_text(encoding='utf-8-sig',errors='replace')
def field(data,k):return re.search(r'(?m)^\s*'+k+r' = ([^\n]+)$',data)[1].strip()
def ships(name):
    items={}
    for v in re.split(r'(?m)^\t\tVESSEL\s*\n\t\t\{',read(name+'.sfs'))[1:]:
        v=v.split('\n\t\t}')[0]
        if field(v,'name').startswith('QL-J5B'):items[field(v,'name')]=v
    return items
def parts(v):
    chunks=re.split(r'(?m)^\t\t\tPART\s*\n\t\t\t\{',v)[1:]
    result={field(c,'uid'):c.split('\n\t\t\t}')[0] for c in chunks}
    assert len(result)==len(chunks)
    return result
def amount(v,k):return sum(map(float,re.findall('name = '+k+r'\s+amount = ([\d.eE+-]+)',v)))
def prop(v):return .005*(amount(v,'LiquidFuel')+amount(v,'Oxidizer'))
lander='QL-J5B-Lander'
mother='QL-J5B-Orbiter'
def position(v,ut):
    # Two-body state at the save epoch. Orbit positions are not docking port positions.
    a,e,inc,lan,w,m,epoch=[float(field(v,key)) for key in ("SMA","ECC","INC","LAN","LPE","MNA","EPH")]
    i,h,w=map(math.radians,(inc,lan,w))
    m+=(ut-epoch)*math.sqrt(207481499473.751/a**3)
    E=m
    for _ in range(7):E-=(E-e*math.sin(E)-m)/(1-e*math.cos(E))
    x=a*(math.cos(E)-e)
    y=a*math.sqrt(1-e*e)*math.sin(E)
    u=x*math.cos(w)-y*math.sin(w)
    z=x*math.sin(w)+y*math.cos(w)
    return u*math.cos(h)-z*math.cos(i)*math.sin(h),u*math.sin(h)+z*math.cos(i)*math.cos(h),z*math.sin(i)
start=ships('landed')
hold=ships('hold8')
end=ships('director-final')
l,b=start[lander],start[mother]
assert field(l,'sit')=='LANDED' and field(b,'sit')=='ORBITING'
assert len(hold)==2 and all(field(v,'sit')=='ORBITING' for v in hold.values())
ut=float(field(read("hold8.sfs"),"UT"))
distance=math.dist(position(hold[lander],ut),position(hold[mother],ut))
print("SFS hold orbital position separation (m), not port range",distance)
assert 2<distance<50
assert len(end)==1
v=next(iter(end.values()))
ids=parts(v)
assert len(parts(l))==17 and len(parts(b))==16 and len(ids)==33
assert set(ids)==set(parts(l))|set(parts(b))
assert field(v,'REF')=='10' and field(v,'sit')=='ORBITING'
ports={uid:field(p,'dockUId') for uid,p in ids.items() if 'name = ModuleDockingNode' in p}
assert len(ports)==2 and all(other!=uid and ports[other]==uid for uid,other in ports.items())
assert v.count('state = Docked (docker)')==v.count('state = Docked (dockee)')==1
a,e=float(field(v,'SMA')),float(field(v,'ECC'))
pe,ap=a*(1-e)-300000,a*(1+e)-300000
assert 99000<pe<ap<101000
print("PASS SFS 17+16 -> 33, same part ids, reciprocal ports",ports,"Vall Pe/Ap",pe,ap)
lm='\n'.join(ids[i] for i in parts(l))
bus='\n'.join(ids[i] for i in parts(b))
assert abs(prop(bus)-prop(b))<.00001
main=prop(l)-prop(lm)
mono=amount(l,'MonoPropellant')-amount(lm,'MonoPropellant')
assert 0<mono<32 and 0<main<prop(l)
assert abs(prop(hold[lander])-prop(lm))<.00001
# QL-J5B-Lander landed fixture mass in tonnes, Terrier vacuum Isp in seconds
ve=345*9.80665
mass=2.917995
dv=ve*math.log(mass/(mass-main))
budget=ve*math.log(mass/(mass-prop(l)))
print("main tons",main,"mono units",mono,"bus tons",prop(bus),"dV",dv,"budget",budget,"margin",budget-dv)
track=read("track.log")
assert 'confirm at 8m' in track and '磁力捕获' in track
assert re.search(r' Hold .*?轴向 8\.\d+',track) or re.search(r' Hold .*?轴向 7\.9\d+',track)
assert "terminal Completed callbacks=0" in track
assert "parts=17 m=2.917995" in track and track.count("confirm at 8m")==1
assert abs(float(re.search(r"budget=([0-9.]+)",track)[1])-budget)<.1
assert re.search(r"result=Completed .*?callbacks=0",track)
assert track.count("peer=True")>=2
assert re.search(r"vessel .*? parts=33 .*? SAS=False RCS=False",track)
assert hashlib.sha256((root/"landed.sfs").read_bytes()).hexdigest().upper()==read("Installed.txt").splitlines()[3].split()[0]
fuel=float(re.search(r'result=Completed .*?cost=([0-9.]+)',track)[1])
assert abs(dv-fuel)<1
assert re.search(r'parts=33 .*?RCS=False throttle=0 input=0 gimbalsLocked=0 warp=0',track)
log=read('KSP.log')
events=[s.split('[QLDirector] ')[1] for s in log.splitlines() if '[QLDirector] ' in s]
print(*events,sep='\n')
assert [x.split(' enter ')[1].split(' ')[1] for x in events if ' enter ' in x]==['起飞与交会','RCS','接口对接']
assert len([x for x in events if ' released ' in x])==3
assert sum(' Completed ' in x for x in events)==1 and not any('fault' in x for x in events)
assert not re.search(r'^\[EXC ',log,re.M)
assert not re.search(r'(?m)^\w*Exception:|^\S+Exception:',read('Player.log'))
print('PASS director, hold, magnet capture, release, cost difference',fuel-dv)
