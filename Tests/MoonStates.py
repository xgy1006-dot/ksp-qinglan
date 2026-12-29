"""Stock KSP1 elements, from https://github.com/Arrowstar/ksptot/blob/master/bodies.ini
Angles in degrees, length in SI. Rotate UT0 elements into the recorded planetarium frame.
"""
from VerifyPassive import *
from math import sin,cos,sqrt,radians
folder=base/'Records'/'Capture'
names=['Tylo','Laythe','Vall','Bop','Pol']
def load():
    epoch=bodies['Kerbin'][0]
    M=radians(179.908753682)
    N=radians(51.566200196)
    theta=np.arctan2(*bodies['Kerbin'][4:6][::-1])-M-epoch*sqrt(mu/13599840256**3)
    def elements(parent,a,e,i,lan,omega,mean):
        g=bodies[parent][1]
        i,lan,omega=radians(i),radians(lan)+theta,radians(omega)
        p=np.array([cos(lan),sin(lan),0])
        q=np.array([-sin(lan)*cos(i),cos(lan)*cos(i),sin(i)])
        p,q=p*cos(omega)+q*sin(omega),q*cos(omega)-p*sin(omega)
        E=mean
        for _ in range(10):E-=(E-e*sin(E)-mean)/(1-e*cos(E))
        b=sqrt(1-e*e)
        return np.r_[a*(p*(cos(E)-e)+q*b*sin(E)),sqrt(g/a)*(-p*sin(E)+q*b*cos(E))/(1-e*cos(E))]
    for name,parent,el in [('Mun','Kerbin',(12000000,0,0,0,0,radians(97.402827904))),
                           ('Minmus','Kerbin',(47000000,0,6,78,38,N)),
                           ('Jool','Sun',(68773560320,.05,1.304,52,0,radians(5.729578037)))]:
        bodies['ref']=np.r_[0,1,1,1,elements(parent,*el)]
        delta=state('ref',epoch,bodies[parent][1])-bodies[name][4:]
        print('frame check',name,'m',norm(delta[:3]),'m/s',norm(delta[3:]))
        assert norm(delta[:3])<3000
    data=[(2825.280042100,600,68500,0,.025,0,0,M),
          (1962.000029236,500,27184,0,0,0,0,M),
          (207.481499474,300,43152,0,0,0,0,N),
          (2.486834944,65,128500,.235,15,10,25,N),
          (.721702080,44,179890,.17085,4.25,2,15,N)]
    for name,(gm,r,a,*el) in zip(names,data):
        soi=a*1000*(gm*1e9/bodies['Jool'][1])**.4
        bodies[name]=np.r_[0,gm*1e9,r*1000,soi,elements('Jool',a*1000,*el)]
    moons['Jool']=names
if __name__=='__main__':
    load()
    with (folder/'moons.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['name','epoch','mu','radius','soi','x','y','z','vx','vy','vz'])
        for name in names:w.writerow([name,*bodies[name]])
    for tag in ('passive','direct'):check(tag)
