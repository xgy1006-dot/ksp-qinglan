"""Build an independent stock sandbox fixture from the Vall module pair.
Only initial conditions. No writes to a live game or to the source save."""
from pathlib import Path
import os,re,sys
retro='--retro' in sys.argv
root=Path(os.environ['TEMP'])/'QingLanKSP_test_3190'/'saves'
folder=root/('QLStation02' if retro else 'QLStation01')
base=(root/'QLDirector01/landed.sfs').read_text(encoding='utf-8-sig')
dec=(root/'PrecisionMun/persistent.sfs').read_text(encoding='utf-8-sig')
def fields(s,**kv):
    for key,val in kv.items():
        s,n=re.subn(r'(?m)^(\t+'+key+r' = ).*$',lambda m:m[1]+str(val),s,count=1)
        assert n,key
    return s
def parts(s):
    return re.findall(r'(?ms)^\t{3}PART\n\t{3}\{\n.*?^\t{3}\}\n',s)
a,b,c=base.split('\n\t\tVESSEL\n')
b=fields(b,name='Meridian',type='Station',lat=0,lon=0,alt=32000,hgt=32000,
         rot='0,0,0,1',SMA=232000,ECC=0,INC=0,LPE=0,LAN=0,MNA=0.768,REF=2,EPH='328623635.70995367')
c=fields(c,name='Polaris',stg=3,nrm='0,1,0',hgt=7.473,SMA=100600,ECC=.99999999,
         INC=89.9,LPE=270,LAN=0,MNA=3.14159265,REF=2)
if retro:
    b=fields(b,alt=20000,hgt=20000,rot='1,0,0,0',SMA=80000,INC=155,LAN=30,MNA=2.01,REF=3)
    c=fields(c,SMA=32000,INC=74,REF=3)
p=parts(c)
assert len(p)==17
old=''.join(p)
def amount(s,name,value):
    left,right=s.split('\t\t\t\t\tname = '+name+'\n')
    return left+'\t\t\t\t\tname = '+name+'\n'+fields(right,amount=value)
def fill(s,f):
    return amount(amount(s,'LiquidFuel',180*f),'Oxidizer',220*f)
p[4]=amount(p[4],'MonoPropellant',75)
p[5]=fill(p[5],.60 if retro else 1)
p[6]=fields(p[6],EngineIgnited='False').replace('stagingEnabled = False','stagingEnabled = True',1)
p[6]=re.sub('(name = ModuleJettison[\\s\\S]*?stagingEnabled = )True',r'\g<1>False',p[6])
cut=next(x for x in parts(dec) if '\n\t\t\t\tname = Decoupler.1\n' in x)
cut=fields(cut,parent=6,istg=1,dstg=1,position='0,-4.16459549,0')
cut=cut.replace('attN = top, 1\n','attN = top, 6\n').replace('attN = bottom, 3\n','attN = bottom, 18\n')
cut=re.sub('(name = ModuleDecouple\\n.*?stagingEnabled = )False',r'\g<1>True',cut,flags=re.S)
p.append(cut)
p.append(fields(fill(p[5],.077 if retro else .19),parent=17,position='0,-5.19632049,0',
                dstg=1).replace('attN = top, 4','attN = top, 17').replace('attN = bottom, 6','attN = bottom, 19'))
p.append(fields(p[6],parent=18,position='0,-6.10882049,0',istg=2,dstg=2).replace('attN = top, 5','attN = top, 18'))
p[6]=p[6].replace('attN = bottom, -1','attN = bottom, 17')
for i in range(17,20):
    p[i]=fields(p[i],cid=4232101000+i,uid=1956406700+i,mid=96121879,persistentId=2878602000+i)
for i in (7,9,11,13):
    p[i]=fields(p[i],parent=18,dstg=1).replace('srfAttach, 5','srfAttach, 18').replace('-3.1070957183837891','-5.93132049')
# A proto-part must be instantiated after its parent.
order=list(range(7))+[17,18,19]+list(range(7,17))
def remap(block):
    return re.sub(r'(?m)^(\t{4}(?:parent = |(?:attN|srfN) = [^,]*, ))(\d+)$',
                  lambda m:m[1]+str(order.index(int(m[2]))),block)
c=c.replace(old,''.join(remap(p[i]) for i in order))
s='\n\t\tVESSEL\n'.join([a,b,c]).replace('QLReturn01 (SANDBOX)',folder.name+' (SANDBOX)')
(folder/'seed.sfs').write_text(s,encoding='utf-8')

# Companion VAB design with the same stock parts, resources and links.
items=parts(c)
def item(i,key):return re.search(r'(?m)^\t{4}'+key+r' = (.*)$',items[i])[1]
ids=[item(i,'name')+'_'+item(i,'cid') for i in range(len(items))]
nodes=[(0,-0),(0.1,-0.1),(.1108553,-.1108553),(.1990267,-.1990267),(.2853027,-.2853027),
       (.981725,-.9125),(0,-.83),(.05,-.05),(.981725,-.9125),(0,-.83)]
def vec(v):return ','.join(f'{x:.8f}' for x in v)
def position(i):
    x,y,z=map(float,item(i,'position').split(','))
    return x,y+10,z
craft=['ship = Polaris'+(' Lite' if retro else ''),'version = 1.12.5','description = Vacuum station shuttle / two isolated Terrier stages',
       'type = VAB','size = 3.5,7.8,3.5','persistentId = 3801234999','rot = 0,0,0,1',
       'missionFlag = Squad/Flags/default','vesselType = Probe']
for i,block in enumerate(items):
    j=int(item(i,'parent'))
    assert not i or j<i
    xyz=position(i)
    relative=vec(a-b for a,b in zip(xyz,position(j))) if i else vec(xyz)
    values=dict(part=ids[i],partName='Part',persistentId=item(i,'persistentId'),pos=vec(xyz),
        attPos='0,0,0',attPos0=relative,rot=item(i,'rotation'),attRot='0,0,0,1',attRot0=item(i,'rotation'),
        mir='1,1,1',symMethod='Radial',autostrutMode='Off',rigidAttachment=True,modCost=0,modMass=0,modSize='0,0,0')
    for field in ['istg','resPri','dstg','sidx','sqor','sepI','attm']:values[field]=item(i,field)
    craft+=['PART','{']+[f' {k} = {v}' for k,v in values.items()]
    for k in range(i+1,len(items)):
        if int(item(k,'parent'))==i:craft.append(' link = '+ids[k])
    if i>=len(nodes):craft.append(' srfN = srfAttach,'+ids[j])
    else:
        for side,k in re.findall(r'\n\t{4}attN = (\w+), (\d+)',block):
            craft.append(f' attN = {side},{ids[int(k)]}_0|{nodes[i][side=="bottom"]}|0')
    if i==0:craft+=[' MODULE',' {','  name = ModuleDockingNode','  stagingEnabled = False','  crossfeed = False',' }']
    for rs,amount,cap in re.findall(r'name = (LiquidFuel|Oxidizer|MonoPropellant)\s+amount = (\S+)\s+maxAmount = (\S+)',block):
        craft+=[' RESOURCE',' {','  name = '+rs,'  amount = '+amount,'  maxAmount = '+cap,
                '  flowState = True','  isTweakable = True','  hideFlow = False',' }']
    for key in ('EVENTS','ACTIONS','PARTDATA'):craft+=[' '+key,' {',' }']
    craft.append('}')
(Path(__file__).resolve().parents[1]/'Jool'/('Polaris-Lite.craft' if retro else 'Polaris.craft')).write_text('\n'.join(craft)+'\n',encoding='utf-8')
