"""Cross-check logged ascents without using the grid planner as an oracle."""
from ClimbAudit import area,root,np,re
from scipy.integrate import solve_ivp

def table(name):
    values=re.search(r' '+name+r'=\{(.*?)\}',(root/'Source/Math/AscentMath.cs').read_text(encoding='utf-8-sig'))[1]
    return np.array(values.split(','),float)
H,P,T,Ht=map(table,['heights','press','temps','tempH'])
def gas(h):
    p=np.interp(h,H,P)
    t=np.interp(h,Ht,T)
    return p,1000*p/(287.05*t),np.sqrt(1.4*287.05*t)

def extract(name):
    raw=(root/'Records'/name).read_text(encoding='utf-8-sig')
    raw=raw[raw.rfind('[QLA] ',0,raw.rfind(' step=0 h=')):]
    lines=re.findall(r'\[QLA\] ([\d.]+) step=[01] h=([\d.]+) ap=[-\d.]+ speed=([\d.]+) pitch=([-\d.]+).* m=([\d.]+) dv=([\d.]+)',raw)
    data=np.array(lines,float)
    t=data[0,0]
    data[:,0]-=t
    data=data[data[:,0]<122]
    split=re.search(r'\[QLA\] ([\d.]+) 抛离一级 m=([\d.]+) dv=([\d.]+)',raw)
    p,rho,c=gas(data[:,1])
    q=.0005*rho*data[:,2]**2
    f=4000*(1+(295/315-1)*p/101.325)
    print(name,'n',len(data),'t, h, V, pitch, m, dv last',data[-1].round(3))
    print('separation',float(split[1])-t,'mass',split[2],'dv',split[3])
    print('derived max sampled q, mass flow residual max t, thrust range kN',q.max(),
          max(abs(data[:,4]-302.325+data[:,0]*4000/(315*9.80665))),min(f),max(f))
    return data

# Independent Dop853 polar integration driven by measured pitch, not the optimizer.
log=extract('Jool/Flight.log')
extract('J5Live/standard/flight.log')
grid=np.arange(1201)/100.
face=[area('QL-J5',18,grid,a,np.ones_like(grid)) for a in (0,.2,.4)]
weights=np.linalg.solve([[1,np.cos(a),np.sin(a)] for a in (0,.2,.4)],face)
mu=3.5316e12;w=2*np.pi/21549.42518309
from ClimbAudit import curve
flux=np.linspace(0,500,5001)
rei=curve('PSEUDOREYNOLDS',flux)
def rates(t,y):
    h,u,v,dv=y;r=600000+h;east=v-r*w;speed=np.hypot(u,east)
    p,rho,c=gas(h)
    pitch=np.deg2rad(np.interp(t,log[:,0],log[:,3]))
    alpha=pitch-np.arctan2(u,east)
    m=302.325-t*4000/(315*9.80665)
    thrust=4000*(1+(295/315-1)*p/101.325)/m
    cd=np.dot([1,np.cos(alpha),abs(np.sin(alpha))],[np.interp(speed/c,grid,a) for a in weights])*np.interp(rho*speed,flux,rei)
    d=.0005*rho*speed*cd/m
    l=d*2.39*np.sin(alpha)*np.cos(alpha)
    return [u,thrust*np.sin(pitch)-d*u+l*east+v*v/r-mu/r**2,
            thrust*np.cos(pitch)-d*east-l*u-u*v/r,thrust]
h0=log[0,1]
h,u,v,dv=solve_ivp(rates,(0,log[-1,0]),[h0,0,w*(600000+h0),0],method='DOP853',
                   max_step=.3,t_eval=log[:,0],rtol=1e-8,atol=1e-7).y
errors=np.array([h-log[:,1],np.hypot(u,v-(600000+h)*w)-log[:,2],dv-log[:,5]])
print('QL-J5 first-stage measured pitch replay h/V/dv RMS',np.sqrt(np.mean(errors**2,axis=1)),
      'max abs',abs(errors).max(axis=1))
