"""Extract only numerical drag-cube faces for two axial stock reference stacks."""
from LaunchCraft import base, root, one, tree, defs, parse, csv
import re

def halo():
    # Build a new two-stage craft with stock tank lengths and matching attachment nodes.
    parts=(base/'Jool/QL-J5.craft').read_text(encoding='utf-8-sig').split('\nPART\n')[:14]
    parts[0]=parts[0].replace('QL-J5','Halo-2').replace('3.75,52,3.75','2.5,24,2.5').replace(
        'QingLan Jool Explorer','Two stage Mainsail and Poodle demonstrator')
    parts[-1]='\n'.join(l for l in parts[-1].splitlines() if '4137108987' not in l)+'\n'
    for i in range(6,9):
        parts[i]=parts[i].replace('Rockomax64.BW_4137108994','Rockomax32.BW_4137108994')
    parts[7]=parts[7].replace('3.73','1.86').replace('-4.65','-2.78')
    parts[8]=parts[8].replace('-3.98','-2.11')
    for i in range(7,len(parts)):
        parts[i]=re.sub(' pos = 0,([0-9.]+),0',lambda m:
            ' pos = 0,'+str(round(float(m[1])+(1.87 if i==7 else 3.74),6))+',0',parts[i])
    path=base/'Records/AscentGeneral/Halo-2.craft'
    path.parent.mkdir(parents=True,exist_ok=True)
    text='\nPART\n'.join(parts)
    if path.exists():
        assert path.read_text()==text, 'refusing to replace a different craft'
    else:
        path.write_text(text)
    return path

db = tree((root/'PartDatabase.cfg').read_text(encoding='utf-8-sig'))
with (base/'Tests'/'ClimbFaces.csv').open('w',newline='') as file:
    w=csv.writer(file)
    w.writerow(['rocket','part','above']+[face+prop for face in ['x','-x','y','-y','z','-z'] for prop in ['Area','Cd']])
    for path in [base/'Jool/QL-J5.craft',halo()]:
        for row in parse(path):
            name=row[3]
            cube=one(defs[name],'DRAG_CUBE',{}) or next(one(z,'DRAG_CUBE') for z in db['PART']
                if one(z,'url').split('/')[-1].replace('_','.')==name)
            choices=cube['cube']
            values=next((z for z in choices if z.startswith('Fairing,' if row[1]==8 else 'Clean,')),choices[0]).split(',')[1:19]
            w.writerow([path.stem,name,[1,2,-1][row[1]] if row[1]<3 else row[2]]+
                       [float(x) for i,x in enumerate(values) if i%3!=2])
