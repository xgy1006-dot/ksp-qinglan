"""Independent frame, time, identity and temperature audit. Only a sampling verdict."""
import argparse, csv, math, struct, subprocess, tempfile
from pathlib import Path

def need(condition, reason):
    if not condition:
        raise ValueError(reason)

def verify(root, export=None, vacuum=False):
    header, part = [s.split() for s in (root/'schema.txt').read_text().splitlines()]
    events=[s.split('\t') for s in (root/'events.tsv').read_text(encoding='utf-8-sig').splitlines()]
    names={int(e[2]): (int(e[3]), e[4]) for e in events if e[1]=='part'}
    need(len(names)==16 and len({p[0] for p in names.values()})==16,'identities')
    phase={int(e[2]):e[3] for e in events if e[1]=='phase'}
    n=len(header)+16*len(part)
    fmt=struct.Struct('<'+'d'*n)
    rows=band=peaks=0
    first=entered=left=last=seq=None
    high=(0,0,0)
    inside=False
    if export: export.writerow(header+part+['name','mode'])
    with (root/'physics.bin').open('rb') as f:
        while True:
            data=f.read(fmt.size)
            if not data:break
            need(len(data)==fmt.size,'truncated frame')
            a=fmt.unpack(data)
            d=dict(zip(header,a))
            ut,dt=d['ut'],d['dt']
            need(0<dt<.06 and abs(dt-d['fixedDt'])<.0001 and d['rate']==d['timeScale']==1 and
                 d['packed']==d['index']==d['analytic']==0,'warp or thermal mode')
            if last is not None:
                need(d['step']==seq+1 and abs(ut-last-dt)<.001,'gap at %.6f'%ut)
            else:first=ut
            last,seq=ut,d['step']
            height=d['height']
            if height<=200000:
                if not inside:
                    need(entered is None,'multiple crossings')
                    entered=ut
                inside=True
                if height>=193000 and d['radialSpeed']<0:band+=1
            elif inside:
                inside=False
                left=ut
            for i in range(16):
                off=len(header)+len(part)*i
                p=a[off:off+len(part)]
                v=dict(zip(part,p))
                uid,name=names[i]
                need(v['id']==uid and d['phase'] in phase,'part/phase mismatch')
                need(all(math.isfinite(v[k]) and v[k]>0 for k in ('temp','skin','maxTemp','skinMaxTemp')),'invalid temperatures')
                if name=='rtg':need(math.isfinite(v['core']),'RTG core missing')
                heat=max(v['skin']/v['skinMaxTemp'],v['temp']/v['maxTemp'])
                if heat>high[0]:high=(heat,uid,ut)
                if heat>=.78:peaks+=1
                if export:export.writerow((*a[:len(header)],*p,name,phase[d['phase']]))
            rows+=1
    if vacuum:
        need(first is not None and entered is None and last-first>=120 and events[-1][2]=='Vacuum' and
             set(phase.values())=={'Vacuum'},'incomplete vacuum run')
    else:need(entered is not None and left is not None and entered-first>=60 and last-left>=120 and band>0,'incomplete atmosphere coverage')
    need(events[-1][1]=='end' and int(events[-1][-2])==rows and not events[-1][-1],'incomplete close or recorder fault')
    print('PASS sampling only, frames=%d partRows=%d inbound200to193=%d above78=%d peak=%.5f id=%d UT=%.3f'%(rows,rows*16,band,peaks,*high))
    return rows,band,peaks,high

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('path',type=Path)
    p.add_argument('--selftest',action='store_true')
    p.add_argument('--vacuum',action='store_true')
    p.add_argument('--csv',type=Path)
    args=p.parse_args()
    if args.selftest:
        with tempfile.TemporaryDirectory(prefix='QLStream') as tmp:
            for case in ('valid','drop','dry'):
                folder=Path(tmp)/case
                subprocess.run([str(args.path.resolve()),str(folder)]+([case] if case!='valid' else []),check=True)
                if case=='dry':
                    need(verify(folder,vacuum=True)[:3]==(6251,0,0),'dry stream')
                elif case=='valid':
                    count,band,alarms,high=verify(folder)
                    need(count==29001 and alarms==1 and high[1]==104 and high[0]==1.2,'one-step spike')
                else:
                    try:verify(folder)
                    except ValueError as e:
                        need('gap at' in str(e),str(e))
                        print('PASS missing 20 ms detected by writer and reader:',e)
                    else:raise RuntimeError('missed gap')
    elif args.csv:
        with args.csv.open('x',newline='',encoding='utf-8-sig') as f:verify(args.path,csv.writer(f),args.vacuum)
    else:verify(args.path,vacuum=args.vacuum)
