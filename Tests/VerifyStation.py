"""Run with the evidence folder as the only argument. No plugin imports."""
import math,re,sys,hashlib
from pathlib import Path
root=Path(sys.argv[1])
retro='--retro' in sys.argv
ref,body,mu,radius,altitude,inc,latitude=('3','Minmus',1765800026.31247,60000,20000,155,70) if retro else ('2','Mun',65138395520.780693,200000,32000,0,89.65)
def read(name):return (root/name).read_text(encoding='utf-8-sig',errors='replace')
def field(data,k):return re.search(r'(?m)^\s*'+k+r' = ([^\n]+)$',data)[1].strip()
def ships(name):
    items={}
    for v in re.split(r'(?m)^\t\tVESSEL\s*\n\t\t\{',read(name+'.sfs'))[1:]:
        v=v.split('\n\t\t}')[0]
        if field(v,'name') in ('Meridian','Polaris'):items[field(v,'name')]=v
    return items
def parts(v):
    chunks=re.split(r'(?m)^\t\t\tPART\s*\n\t\t\t\{',v)[1:]
    result={field(c,'uid'):c.split('\n\t\t\t}')[0] for c in chunks}
    assert len(result)==len(chunks)
    return result
def amount(v,k):return sum(map(float,re.findall('name = '+k+r'\s+amount = ([\d.eE+-]+)',v)))
def prop(v):return .005*(amount(v,'LiquidFuel')+amount(v,'Oxidizer'))
lander='Polaris'
mother='Meridian'
def position(v,ut):
    # Two-body state at the save epoch. Orbit positions are not docking port positions.
    a,e,inc,lan,w,m,epoch=[float(field(v,key)) for key in ("SMA","ECC","INC","LAN","LPE","MNA","EPH")]
    i,h,w=map(math.radians,(inc,lan,w))
    m+=(ut-epoch)*math.sqrt(mu/a**3)
    E=m
    for _ in range(7):E-=(E-e*math.sin(E)-m)/(1-e*math.cos(E))
    x=a*(math.cos(E)-e)
    y=a*math.sqrt(1-e*e)*math.sin(E)
    u=x*math.cos(w)-y*math.sin(w)
    z=x*math.sin(w)+y*math.cos(w)
    return u*math.cos(h)-z*math.cos(i)*math.sin(h),u*math.sin(h)+z*math.cos(i)*math.cos(h),z*math.sin(i)
start=ships("pad")
before,station=start[lander],start[mother]
assert field(before,"sit")=="LANDED" and field(before,"REF")==ref
assert float(field(before,"lat"))>=latitude
assert field(station,"REF")==ref and abs(float(field(station,"INC"))-inc)<.001
assert abs(float(field(station,"SMA"))-radius-altitude)<1
assert len(parts(before))==20 and len(parts(station))==16
hold=ships("hold8")
end=ships("station-final")
assert len(hold)==2 and len(end)==1
ut=float(field(read("hold8.sfs"),"UT"))
sep=math.dist(position(hold[lander],ut),position(hold[mother],ut))
print("8 m hold COM separation, m",sep)
assert 8<sep<40
merged=next(iter(end.values()))
assert field(merged,"REF")==ref and field(merged,"sit")=="ORBITING"
ids=parts(merged)
survivors=set(parts(hold[lander]))
dropped=set(parts(before))-survivors
print("Dropped parts",sorted(field(parts(before)[i],"name") for i in dropped))
assert sorted(field(parts(before)[i],"name") for i in dropped)==sorted(["Decoupler.1","fuelTank","liquidEngine3.v2"]+["landingLeg1-2"]*4)
assert set(ids)==survivors|set(parts(station)) and len(ids)==29
ports={uid:field(p,"dockUId") for uid,p in ids.items() if "name = ModuleDockingNode" in p}
assert len(ports)==2 and all(uid!=peer and ports[peer]==uid for uid,peer in ports.items())
assert merged.count("state = Docked (docker)")==merged.count("state = Docked (dockee)")==1
a,e=float(field(merged,"SMA")),float(field(merged,"ECC"))
pe,ap=a*(1-e)-radius,a*(1+e)-radius
print("Docked IDs",ports,body,"Pe Ap INC",pe,ap,field(merged,"INC"))
assert altitude-1000<pe<ap<altitude+1000 and abs(float(field(merged,"INC"))-inc)<.1

after='\n'.join(ids[i] for i in survivors)
bus='\n'.join(ids[i] for i in parts(station))
assert abs(prop(bus)-prop(station))<.0001
assert abs(prop(hold[lander])-prop(after))<.0005
assert 0<prop(after)<prop(before)
track=read('track.log')
assert 'terminal Completed callbacks=0' in track and track.count('confirm at 8m')==1
assert track.count('peer=True')>=2
assert re.search(r'parts=29 .*?SAS=False RCS=False throttle=0 input=0 gimbalsLocked=0 warp=0',track)
assert re.search(r' Hold .*?轴向 (?:8\.0|7\.9)',track)
log=read('KSP.log')
events=[s.split('[QLDirector] ')[1] for s in log.splitlines() if '[QLDirector] ' in s]
assert [x.split(' enter ')[1].split(' ')[1] for x in events if ' enter ' in x]==['地面至轨道站','RCS','接口对接']
assert sum(' released ' in x for x in events)==3 and sum(' Completed ' in x for x in events)==1
assert not any('fault' in x for x in events)
assert len(re.findall(r'\[QLStation\].*? separate ',log))==1
print('Fuel before, kg',prop(before)*1000,'after, kg',prop(after)*1000,'station, kg',prop(bus)*1000)
print('Monopropellant before/after, kg',amount(before,'MonoPropellant')*4,amount(after,'MonoPropellant')*4)
print('PASS stock staging, reciprocal magnetic docking and control release')
print(*events,sep='\n')

assert '磁力捕获' in track or re.search('Docked \\(docker\\)',track)
# Bound the main-engine integral even without exact timing of all RCS pulses.
def dry(items):return sum(float(field(p,'mass')) for p in items)
d0=dry(parts(before).values())
d1=dry(ids[i] for i in survivors)
p0=prop(before)
p1=prop('\n'.join(parts(before)[i] for i in survivors))
m0=amount(before,'MonoPropellant')*.004
m1=amount(after,'MonoPropellant')*.004
cut=float(re.search(r'\[QLStation\] [0-9.]+ 级间分离 dv=\S+ m=(\S+)',log)[1])
discarded=cut-d0-m0-p1
assert 0<=discarded<.04
ve=345*9.80665
dv1=ve*math.log((d0+m0+p0)/cut)
def dv2(mono):return ve*math.log((d1+mono+p1)/(d1+mono+prop(after)))
logged=float(re.search(r'result=Completed .*?cost=([\d.]+)',track)[1])
assert dv1+dv2(m0)-1<logged<dv1+dv2(m1)+1
print('Main fuel burned kg',1000*(p0-prop(after)-discarded),'dropped kg',1000*discarded)
print('Main dV bounds / integrated m/s',dv1+dv2(m0),dv1+dv2(m1),logged)
print('Flight UT s',float(events[-1].split()[0])-float(events[0].split()[0]))
for name in ('arc6','arc7'):
    if not (root/(name+'.sfs')).exists():continue
    v=ships(name)[lander]
    print(name,'INC',field(v,'INC'),'SMA',field(v,'SMA'))
stacks=re.findall(r'(?m)^\[EXC .*?\n\s*([^\n]+)',log)
print('KSP exceptions by top frame', {line:stacks.count(line) for line in set(stacks)})
assert all('AppUIInputPanel.RefreshUI' in x or 'MonoBehaviour.StartCoroutine' in x or 'AlarmClockUIAddPane' in x for x in stacks)
assert not re.search(r'\[QLDirector\].* (Failed|fault) ',read('Player.log'))
