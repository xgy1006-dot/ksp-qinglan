"""Verify C# solar + satellite patch solutions independently with DOP853.
Use prior QL-J5 two-burn shooting and powered circularization (same parking model)."""
from MoonStates import *
from PoweredComparison import split,brake,wet,dry,ve,motor
import sys
saved="--saved" in sys.argv
from itertools import groupby


def saved_departure(tag,p):
    with (folder/'parking.csv').open(encoding='utf-8-sig') as f:
        plan=np.array(next(row for row in csv.reader(f) if row[0]==tag)[1:],float)
    t,t2=plan[:2]
    y=plan[2:8]
    gm=bodies['Kerbin'][1]
    m=wet
    spent=0.
    for i in range(2):
        dv=plan[8+i*3:11+i*3]
        end,d,_=motor(m,norm(dv))
        arc=prop(y,gm,d,(m,unit(dv)))
        assert norm(arc(np.linspace(0,d,500))[:3],axis=0).min()>671000
        t+=d
        y=arc(d)
        m=end
        spent+=norm(dv)
        if i==0:
            coast=prop(y,gm,t2-t)
            rr=norm(coast(np.linspace(0,t2-t,5000))[:3],axis=0)
            assert rr.min()>671000 and rr.max()<8000000
            y=coast(t2-t)
            t=t2
    escape=prop(y,gm,p[2]-t)
    clearance(escape,t,p[2]-t,moons['Kerbin'],gm)
    residual=escape(p[2]-t)-p[12:18]
    print('  C# ignition replay',tag,'dv',spent,'exit position/velocity error',norm(residual[:3]),norm(residual[3:]))
    assert norm(residual[:3])<50 and norm(residual[3:])<.001
    return m,spent

def inclination(s):
    return math.degrees(math.acos(unit(cross(s[:3],s[3:]))[2]))

def compare():
    load()
    init={}
    report=[]
    gm=bodies['Jool'][1]
    target=6250000.
    for tag in ['direct','passive']:
        rows,dep,pe=check(tag)
        m,dv=saved_departure(tag,rows[0][1]) if saved else split(dep)
        trim=sum(p[5] for _,p in rows)
        q,end=brake(pe,m*math.exp(-trim/ve))
        total=dv+trim+q
        init[tag]=rows,m,dv,total
        report.append((tag,dv,trim,q,total,0,end-dry,rows[-1][1][1],0,0,inclination(pe)))
    with (folder/'passes.csv').open(encoding='utf-8-sig') as f:
        table=list(csv.reader(f))[1:]
    for case,group in groupby(table,lambda row:row[0]):
        tag=case.split('-')[0]
        rows,m,dv,reference=init[tag]
        data=[(a[1],np.array(a[2:],float)) for a in group]
        planet,j=data[0]
        prev,p=rows[-2]
        start=state(prev,p[2])+p[12:18]
        trim=norm(j[17:20]-start[3:])
        assert abs(j[20]-trim)<1e-6
        trim+=sum(x[5] for _,x in rows[:-2])
        start[3:]=j[17:20]
        epoch=p[2]
        dr=dv_err=0.
        def compare_endpoint(s,goal):
            nonlocal dr,dv_err
            dr=max(dr,norm(s[:3]-goal[:3]))
            dv_err=max(dv_err,norm(s[3:]-goal[3:]))
            assert dr<2 and dv_err<.002,(case,dr,dv_err)
        print(case)
        for name,x in data:
            solar=name=='Jool'
            centre=mu if solar else gm
            dt=x[0]-epoch
            assert dt>0
            arc=prop(start,centre,dt)
            clearance(arc,epoch,dt,planets if solar else names,centre)
            hit=arc(dt)-state(name,x[0],centre)
            compare_endpoint(hit,x[5:11])
            if solar:
                start=x[5:11]
                epoch=x[0]
                continue
            soi=bodies[name][3]
            assert abs(norm(x[5:8])-soi)<.01 and abs(norm(x[11:14])-soi)<.01
            assert x[5:8]@x[8:11]<0 and x[11:14]@x[14:17]>0
            dt=x[2]-x[0]
            arc=prop(x[5:11],bodies[name][1],dt)
            peri=arc(x[1]-x[0])
            alt=norm(peri[:3])-bodies[name][2]
            assert abs(norm(peri[:3])-x[3])<.02 and alt>=(64000 if name=='Laythe' else 14000)
            compare_endpoint(arc(dt),x[11:17])
            epoch=x[2]
            start=state(name,epoch,gm)+x[11:17]
            e=start[3:]@start[3:]/2-gm/norm(start[:3])
            print(' ',name,'alt km',round(alt/1000,4),'turn',round(x[4],4),'post-encounter Jool energy MJ/kg',round(e/1e6,6))
        dt=j[1]-epoch
        assert dt>0
        arc=prop(start,gm,dt)
        clearance(arc,epoch,dt,names,gm)
        pe=arc(dt)
        assert abs(norm(pe[:3])-target)<.2 and abs(unit(pe[:3])@pe[3:])<.001
        assert abs(norm(pe[3:])-math.sqrt(gm/target)-j[21])<.001
        capture,end=brake(pe,m*math.exp(-trim/ve))
        total=dv+trim+capture
        assert abs(ve*math.log(wet/end)-total)<1e-6
        print('  errors m, m/s',dr,dv_err,'total',total,'saved',reference-total)
        report.append((case,dv,trim,capture,total,reference-total,end-dry,j[1],dr,dv_err,inclination(pe)))
    assert len(report)==12
    with (folder/('saved.csv' if saved else 'comparison.csv')).open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['case','departure_mps','retarget_mps','circularize_mps','total_mps','saved_vs_same_route_mps','propellant_left_kg','peri_ut','max_patch_m','max_patch_mps','inclination_deg'])
        w.writerows(sorted(report,key=lambda a:a[4]))
if __name__=='__main__':compare()
