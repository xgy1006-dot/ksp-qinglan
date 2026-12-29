from check import *
if __name__=='__main__':
    rng=np.random.default_rng(315)
    noise=np.column_stack((rng.uniform(-.02,.02,1000),rng.normal(0,.003,(1000,3))))
    rows=readback()
    out=[]
    for i in (0,1,7):
        for f in (.05,.1,.15,.2,.25,.3,.4,.5,.6,.7,.8):
            m=stress(rows[i],noise,f)
            out.append(dict(id=i,fraction=f,**m))
        best=min(out[-11:],key=lambda x:x['tcm_p95'])
        print(i, 'best P95',best, 'mid',out[-4]["tcm_p95"])
    save(out,'timing.csv')
