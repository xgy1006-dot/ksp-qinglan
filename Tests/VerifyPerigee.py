"""Independent SFS checks for the original 001 parking-orbit replay (Python 3)."""
import math,re,struct,hashlib,zipfile
from pathlib import Path
root=Path('Records/Perigee')
live=root/'Live'
def read(p):return p.read_text(encoding='utf-8-sig',errors='replace')
def decode(p):return bytes.fromhex(read(p))
data=decode(root/'Original.coast')
assert data[238:]==decode(root/'Earlier.coast')[238:]
assert data[290:297]==b'\x06Kerbin'
def take(fmt,offset):return struct.unpack_from('<'+fmt,data,offset)
mu,rad,safe,soi=take('4d',297)
depart,exit=take('2d',297+12*8)
target=take('6d',297+22*8)
first,last,trim=take('3d',238)
print('identical route',first+last+trim,'first',first,'depart',depart,'exit',exit)
def field(s,key):return float(re.search(r'(?m)^\s*'+key+r' = ([^\n]+)$',s)[1])
def saved(path):
    s=read(path)
    craft=s.split('\n\t\t\tname = QL-J5A\n',1)[1].split('\n\t\t}',1)[0]
    assert len(re.findall(r'(?m)^\s*PART\s*$',craft))==16
    tons=.005*sum(float(n) for n in re.findall('name = (?:LiquidFuel|Oxidizer)\\s+amount = ([0-9.]+)',craft))
    a,e,ref,epoch,mean=[field(craft,k) for k in ['SMA','ECC','REF','EPH','MNA']]
    print(path.name,'ref',ref,'propellant t',tons,'a',a,'e',e,'pe',a*(1-e)-rad if ref==1 else 'solar')
    return tons,a,e,ref,epoch,mean
start=saved(live/'park.sfs')
mid=next(live.glob('*-Kick.sfs'))
one=saved(mid)
assert one[3]==1 and one[1]*(1-one[2])>safe and one[1]*(1+one[2])<8000000
print('ellipse ap',one[1]*(1+one[2])-rad)
def record(path):
    block=re.search(r'COAST\s*\{([^}]+)\}',read(path))[1]
    return bytes.fromhex(''.join(re.findall('data = (\\w+)',block)))
assert record(mid)[:4]==struct.pack('<i',3)
two=saved(next(live.glob('*-Leaving.sfs')))
final=saved(live/'transfer-final.sfs')
assert final[3]==0 and two[3]==1 and two[2]>1
assert abs(two[0]-final[0])<1e-6 and start[0]>one[0]>two[0]
mass=48.130001068115234
m1=mass-start[0]+one[0];m2=mass-start[0]+two[0]
ve=350*9.80665
print("fuel kg",(mass-m1)*1000,(m1-m2)*1000)
print("dv m/s",ve*math.log(mass/m1),ve*math.log(m1/m2),"sum",ve*math.log(mass/m2))
assert ve*math.log(mass/m2)<first+100
_,a,e,_,epoch,m=two
H=math.acosh((1-soi/a)/e)
cross=epoch+(e*math.sinh(H)-H-m)/math.sqrt(mu/(-a)**3)
speed=math.sqrt(mu*(2/soi-1/a))
print("SOI from SFS dt",cross-exit,"speed error",speed-math.hypot(*target[3:]))
# Reconstruct the solar trajectory after the actual SOI patch. Kerbin's
# stock circular orbit starts at M=3.14. Align the axes to the saved ephemeris.
solar=read(live/'08-Transfer.sfs').split('\n\t\t\tname = QL-J5A\n')[1]
a,e,I,w,h,M,T=[field(solar,k) for k in ('SMA','ECC','INC','LPE','LAN','MNA','EPH')]
gm=take('d',82+6*8)[0]
assert abs(gm-1.1723327948324905e18)<1e8
t0,X,Y=take("3d",297+4*8)
R=13599840256
n=math.sqrt(gm/R**3)
angle=math.atan2(Y,X)
I,w,h=map(math.radians,(I,w,h))
h+=angle-3.14-n*t0
def sun(t):
    m=M+(t-T)*math.sqrt(gm/a**3)
    E=m
    for _ in range(12):E-=(E-e*math.sin(E)-m)/(1-e*math.cos(E))
    u=math.sqrt(gm/a)/(1-e*math.cos(E))
    b=math.sqrt(1-e*e)
    def rotate(x,y):
        U=x*math.cos(w)-y*math.sin(w)
        Q=x*math.sin(w)+y*math.cos(w)
        return U*math.cos(h)-Q*math.cos(I)*math.sin(h), U*math.sin(h)+Q*math.cos(I)*math.cos(h),Q*math.sin(I)
    pos=rotate(a*(math.cos(E)-e),a*b*math.sin(E))
    vel=rotate(-u*math.sin(E),u*b*math.cos(E))
    theta=angle+n*(t-t0)
    x,y=R*math.cos(theta),R*math.sin(theta)
    return [z-k for z,k in zip(pos+vel,(x,y,0,-y*n,x*n,0))]
lo,hi=exit-300,exit+300
for _ in range(55):
    t=(lo+hi)*.5
    if math.hypot(*sun(t)[:3])>soi:hi=t
    else:lo=t
v=sun(t)
print('solar SFS propagated back to SOI, dt,dR,dV',t-exit,math.dist(v[:3],target[:3]),math.dist(v[3:],target[3:]))
assert abs(t-exit)<2 and math.dist(v[:3],target[:3])<5000 and math.dist(v[3:],target[3:])<.1
log=read(live/'KSP.log')
exceptions=re.findall(r'(?m)^\[EXC [^\n]+\n\s*(\S+)',log)
print("WARNING KSP UI exceptions",len(exceptions),set(exceptions))
assert all(x=="KSP.UI.Screens.AppUIInputPanel.RefreshUI" for x in exceptions)
for line in log.splitlines():
    if '[QLJ]' in line and (' ARM ' in line or ' OFF ' in line or ' SOI ' in line):print(line)
assert log.count(" ARM 离轨")==log.count(" OFF 离轨")==2
assert "terminal reached=True" in read(live/'track.log') and 'throttle=0 callbacks=0 rate=1' in read(live/'track.log')
assert not re.search(r'\[QLDirector\].*(?:fault|Failed)',log)
with zipfile.ZipFile('QingLan-Transfer.zip') as z:
    dll=z.read('GameData/QingLan/Plugins/QingLan.dll')
    assert dll==Path('Build/QingLan.dll').read_bytes()
    assert hashlib.sha256(dll).hexdigest().upper()==read(live/'Installed.txt').split()[0]
print('PASS original route, two burns, v3 coast, Kerbin escape, solar orbit, handback, DLL')
