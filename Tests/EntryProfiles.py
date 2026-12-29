# Download the public KSPTOT bodies.ini to Build/EntryBodies.ini before refreshing.
# Only tabulate density. Plugin uses the actual body's atmosphere methods at runtime.
from pathlib import Path
import configparser, csv
from math import pi
from numpy import interp
root = Path(__file__).resolve().parents[1]
ini = configparser.ConfigParser(strict=False,interpolation=None)
ini.read(root/'Build/EntryBodies.ini',encoding='utf-8-sig')
with (root/'Records/Entry/density.csv').open('w',newline='') as dest:
    w=csv.writer(dest)
    for name in ['Kerbin','Duna','Eve','Laythe','Jool']:
        d=ini[name]
        data=lambda key:[float(v) for v in d[key].split(',') if v.strip()]
        top=float(d['atmoHgt'])
        def density(h):
            press=interp(h,data('atmoPressAlts'),data('atmoPressPresses'))
            temp=interp(h,data('atmoTempAlts'),data('atmoTempTemps'))
            return max(0,press*1000*float(d['atmoMolarMass'])/(8.31446*temp))
        w.writerow([name,float(d['gm'])*1e9,float(d['radius'])*1000,top*1000,2*pi/float(d['rotperiod'])]+
                   [round(density(top*i/400),11) for i in range(400)]+[0])

