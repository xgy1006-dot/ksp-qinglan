"""Independent stock drag-cube evaluation, flight integration and terminal SFS checks."""
from pathlib import Path
import csv, sys, re, math
import numpy as np
from LaunchCraft import tree, one, num

root=Path(__file__).resolve().parents[1]
out=root/'Records/AscentGeneral'
cfg=tree((root.parent/'Physics.cfg').read_text(encoding='utf-8-sig'))
def curve(name,x):
    k=np.array([s.split() for s in cfg['DRAG_'+name][0]['key']],float)
    x=np.clip(x,k[0,0],k[-1,0])
    j=np.searchsorted(k[:,0],x).clip(1,len(k)-1)
    width=k[j,0]-k[j-1,0]
    u=(x-k[j-1,0])/width
    return ((1-u)**2*((1+2*u)*k[j-1,1]+width*u*k[j-1,3])+
            u*u*((3-2*u)*k[j,1]-width*(1-u)*k[j,2]))
def area(craft,n,m,alpha,flux):
    with (root/'Tests/ClimbFaces.csv').open() as f:
        rows=[r for r in csv.reader(f) if r[0]==craft][:n]
    cubes=np.array([r[3:] for r in rows],float).reshape(-1,6,2)
    for i,row in enumerate(rows):
        j=int(row[2])
        if j<0:continue
        cover=min(cubes[j,3,0],cubes[i,2,0])
        cubes[j,3,0]-=cover
        cubes[i,2,0]-=cover
    return face_area(cubes,m,alpha,flux)

def face_area(cubes,m,alpha,flux):
    tip,tail,side,mult,power=[curve(k,m) for k in ('TIP','TAIL','SURFACE','MULTIPLIER','CD_POWER')]
    total=0
    for i in range(6):
        dot=np.cos(alpha) if i in (2,3) else np.abs(np.sin(alpha))*.5
        weight=side+dot*((tip if i%2==0 else tail)-side)
        for a,cd in cubes[:,i]:
            total+=weight*a*curve('CD',cd)**power
    return total*mult*curve('PSEUDOREYNOLDS',flux)*num(cfg,'dragMultiplier')*num(cfg,'dragCubeMultiplier')
def flight(folder,partial=False):
    with (folder/'Climb/flight.csv').open() as f:
        lines=f.readlines()
    data=np.genfromtxt(lines[:-1] if partial else lines,delimiter=',',names=True)
    h=data['h'];t=data['ut'];q=data['q'];u=data['u'];air=data['air'];m=data['mass']
    thrust=data['thrust'];accel=thrust/m;D=data['drag']/m
    i=np.flatnonzero(thrust>0)[0]
    dt=np.diff(t)
    print('dt range',dt.min(),dt.max(),'powered start UT',t[i],'samples',len(t))
    print('peak q/g/alpha',max(q),max(accel)/9.81,max(data['aoa'][q>5]))
    trace=(folder/'Climb/track.log').read_text(encoding='utf-8-sig')
    occ=[s.split(' occ=')[1].split(',') for s in trace.splitlines() if ' occ=' in s]
    coeff=[s.split(' Cd=')[1].split(',') for s in trace.splitlines() if ' Cd=' in s]
    for stage,n in [(2,13),(0,9)]:
        use=(data['stage']==stage)&(q>.05)
        if not use.any():continue
        pred=area('Halo-2',n,data['mach'][use],np.deg2rad(data['aoa'][use]),2000*q[use]/air[use])
        ratio=pred*q[use]/data['drag'][use]
        print(stage,'CdA median relative bias, MAPE, p95(abs)',np.median(ratio-1),np.mean(abs(ratio-1)),np.quantile(abs(ratio-1),.95))
        if coeff:
            assert len(occ)==len(coeff)==13
            faces=np.stack([np.array(occ[:n],float),np.array(coeff[:n],float)],axis=2)
            if stage==0:
                # Same nozzle exposure approximation as ClimbSurvey, after separation.
                faces[8,3,0]=float(next(s for s in trace.splitlines() if " cubes=" in s and
                    "liquidEngine2-2.v2" in s).split(" cubes=")[1].split(",")[3])
            live=face_area(faces,data['mach'][use],np.deg2rad(data['aoa'][use]),2000*q[use]/air[use])
            error=live*q[use]/data['drag'][use]-1
            print(stage,'pad coefficients bias, MAPE, p95(abs)',np.median(error),np.mean(abs(error)),np.quantile(abs(error),.95))
    print('stage transitions',[(round(t[j]-t[i],2),data['stage'][j],h[j],m[j]) for j in np.where(np.diff(data['stage'])!=0)[0]+1])
    print('drag air integral',np.trapezoid(D,t),'dV',np.trapezoid(accel,t),'t',t[-1]-t[i],'logged',data['dv'][-1])
    obt=data['obt']
    east=np.sqrt(np.maximum(0,obt**2-u**2))
    pitch=np.deg2rad(data['pitch'])
    along=(u*np.sin(pitch)+east*np.cos(pitch))/obt
    drag=D*(u*u+east*(east-(600000+h)*2*np.pi/21549.42518309))/(obt*np.maximum(.1,air))
    grav=3.5316e12*u/(obt*(600000+h)**2)
    steer=accel*(1-along)
    ps=np.where(data['stage']==2,285/310,90/350)
    pressure=accel*(1/(1+(ps-1)*data['pressure']/101.325)-1)
    losses=np.array([np.trapezoid(x[i:],t[i:]) for x in [drag,grav,steer,pressure]])
    print('approx projected drag, gravity, steering, separate pressure, unresolved normal+yaw+timing',
          losses,data['dv'][-1]-(obt[-1]-obt[i])-sum(losses[:3]))
    print('burn durations s and dV',[(stage,np.count_nonzero((data['stage']==stage)&(thrust>0))*.02,
         np.sum(accel[data['stage']==stage])*.02) for stage in (2,0)])
    if partial:return
    assert max(abs(dt-.02))<.0001 and abs(np.trapezoid(accel,t)-data['dv'][-1])<.02
    assert np.array_equal(np.unique(data['stage']),[0,1,2,3])
    def read(label):
        state=one(tree((folder/(label+'.sfs')).read_text(encoding='utf-8-sig'))['GAME'][0],'FLIGHTSTATE')
        v=next(v for v in state['VESSEL'] if one(v,'name')=='Halo-2')
        resources=[r for p in v['PART'] for r in p.get('RESOURCE',[])]
        amounts=[sum(num(r,'amount') for r in resources if one(r,'name')==name) for name in ('LiquidFuel','Oxidizer')]
        print(label,len(v['PART']),amounts,sum(amounts)*.005,'t')
        return v,one(v,'ORBIT'),sum(amounts)*.005
    before,_,fuel=read('before')
    ship,orb,left=read('terminal')
    a=num(orb,'SMA');e=num(orb,'ECC');pe=a*(1-e)-600000;ap=a*(1+e)-600000
    print('body Pe Ap e i',one(orb,'REF'),pe,ap,e,num(orb,'INC'))
    assert len(before['PART'])==13 and len(ship['PART'])==9 and one(orb,'REF')=='1'
    assert max(abs(pe-100000),abs(ap-100000))<2000 and num(orb,'INC')<.5
    assert abs(fuel-72)<.01 and 0<left<24 and abs(m[-1]-left-6.13)<.01
    log=(folder/'Climb/track.log').read_text(encoding='utf-8-sig')
    assert 'terminal Completed input=0' in log and 'throttle=0' in log.splitlines()[-1]
    print('PASS independent terminal')
if __name__=='__main__':
    flight(Path(sys.argv[1]),'--partial' in sys.argv)
