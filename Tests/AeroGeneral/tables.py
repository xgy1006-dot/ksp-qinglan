"""Rebuild the small SI profile tables using the same reference as Tests/EntryProfiles.py."""
import configparser,csv,numpy as np
from pathlib import Path
here=Path(__file__).resolve().parent
base=here.parents[1]
c=configparser.ConfigParser(strict=False,interpolation=None)
c.read(base/'Build/EntryBodies.ini',encoding='utf-8-sig')
def lines(file):
    with open(file,encoding='utf-8-sig') as f:return list(csv.reader(f))
soi={r[0]:float(r[4]) for src in ['Flyby/bodies.csv','Records/Capture/moons.csv'] for r in lines(base/src)[1:]}
profiles={a[0]:a for a in lines(base/'Records/Entry/density.csv')}
for name,*_ in lines(here/'bodies.csv')[1:]:
    d=c[name]
    def a(k):return [float(v) for v in d[k].split(',') if v.strip()]
    h=np.linspace(0,float(d['atmoHgt']),401)
    pressure=np.interp(h,a('atmoPressAlts'),a('atmoPressPresses'))
    temp=np.interp(h,a('atmoTempAlts'),a('atmoTempTemps'))
    density=np.maximum(0,pressure*1000*float(d['atmoMolarMass'])/(8.31446*temp))
    density[-1]=0
    row=profiles[name]
    assert np.max(abs(density-np.array(row[5:],float)))<1e-10
    if name=='Jool':
        # Retain the legacy interpolation as a negative control only.
        np.savetxt(here/'coarse.txt',np.array(row[5:],float),fmt='%.12g')
        height,pressure,temp,curve=np.array(lines(base/'Records/J5A/air.csv'),float).T
        h=height/1000
        temp=temp+29.85*curve
        density=pressure*1000/(3779.3*temp)
        row=row[:5]+list(density)
    with open(here/(name+'.csv'),'w',newline='') as f:
        w=csv.writer(f)
        w.writerow([name,*row[1:5],soi[name]])
        w.writerow(['h_m','kPa','Kelvin','kg_m3'])
        w.writerows(zip(h*1000,pressure,temp,row[5:]))
    print(name,row[1:5],soi[name],density[0])
