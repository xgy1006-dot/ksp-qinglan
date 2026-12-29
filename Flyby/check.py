"""KSP node check + reproducible, paired departure-error sensitivity experiment.
Simulator uses patched conics, ideal burns, an independent solar midcourse correction,
and does not represent the dispersion of a particular engine.
"""
import re
from windows import *
def readback():
    with (here/'candidates.csv').open() as f:
        rows=[{k:float(v) for k,v in row.items()} for row in csv.DictReader(f)]
    logs=(here/'validation.log').read_text(encoding='utf-8-sig').splitlines()
    result={}
    assert logs[-1].endswith('done remaining=0')
    for i,row in enumerate(rows):
        parts=[l for l in logs if l.startswith(f'[GA4] #{i} ')]
        if not any(' verify ' in l for l in parts):continue
        assert 'Mun(' in parts[0] and 'Duna(' in parts[0]
        vals=dict(re.findall(r'(\w+)=([^ ]+)'," ".join(parts)))
        assert vals["body"]=="Duna" and vals["end"]=="FINAL"
        r={k:float(v) for k,v in vals.items() if k not in ('body','end')}
        assert abs(r['ut']-row['depart'])<.001 and abs(r['mun']-row['mun_height'])<10
        assert max(abs(r['pe']-100000),abs(r['ap']-100000))<.5
        assert abs(r['total']-row['total'])<.1
        result[i]=row|r
    return result

def stress(row,noise,fraction=.5):
    t=row['depart']-epoch+noise[:,0]
    v=np.array([row[k] for k in ('prograde','normal','radial')])+noise[:,1:]
    tx,a,b,peri,good,ts,te,ov=fly(t,*v.T)
    ti=row['duna_entry']-epoch
    tc=row['escape']-epoch+(row['duna_entry']-row['escape'])*fraction
    r,u=drift(a,b,S,tc-tx)
    start_error=length(aim(tc,r,u,ti)[0])
    w=u.copy()
    for _ in range(3):
        miss=aim(tc,r,w,ti)[0]
        j=np.stack([(aim(tc,r,w+s,ti)[0]-miss)*1e4 for s in np.eye(3)*1e-4],axis=-1)
        w-=np.linalg.solve(j,miss[...,None])[...,0]
    final_error,brake=aim(tc,r,w,ti)
    correction=length(w-u)
    ok=good & (peri>20000) & (tx<tc) & (length(final_error)<.1)
    if not ok.all():raise ValueError(f'{sum(~ok)} trials failed in family {row["family"]}')
    total=length(v)+brake+correction
    return dict(min_alt_km=peri.min()/1e3,raw_p95_km=np.percentile(start_error,95)/1e3,
                tcm_median=np.median(correction),tcm_p95=np.percentile(correction,95),
                budget_p95=np.percentile(total,95))
if __name__=="__main__":
    rng=np.random.default_rng(315)
    noise=np.column_stack((rng.uniform(-.02,.02,1000),rng.normal(0,.003,(1000,3))))
    results=[]
    for i,row in readback().items():
        m=stress(row,noise)
        results.append(dict(id=i,**row,**m))
        print(i,*[round(v,4) for v in [row['total'],m["raw_p95_km"],m['tcm_p95'],m['budget_p95']]])
    save(results,'verified.csv')
