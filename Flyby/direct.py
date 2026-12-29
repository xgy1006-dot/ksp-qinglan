from windows import *
def direct(z,ti):
    t,p,n,r=z.T
    x,y,dt,_=outbound(*inject(t,p,n,r),K,sk)
    a,b=planet("Kerbin",t+dt)
    return aim(t+dt,x+a,y+b,ti)
if __name__=='__main__':
    # Local sweep about the previous verified direct flight, also including
    # the dates of the top assist candidate. This omits interference by moons.
    k,delay=np.meshgrid(np.arange(-10,11),np.arange(-300000,550000,10000))
    ti=285678569.42-epoch+delay.ravel()
    z=np.zeros((ti.size,4))
    z[:,0]=k.ravel()*2*np.pi/(w0-sqrt(S/length(data['Kerbin'][4:7])**3))
    z[:,1]=605.25
    with np.errstate(all='ignore'):
        for i in range(16):
            jac=np.stack([(direct(z+s,ti)[0]-direct(z,ti)[0])*1e4 for s in np.eye(4)[:3]*1e-4],axis=-1)
            dz=np.linalg.solve(jac,direct(z,ti)[0][...,None])[...,0]
            z[:,:3]-=mul(dz,1/np.maximum(1,length(dz)/150))
        error,b=direct(z,ti)
    cost=b+length(z[:,1:])
    valid=(length(error)<.05)&np.isfinite(cost)
    for label,mask in [('all',valid),('same entry date',valid&(delay.ravel()==270000)),('original date',valid&(delay.ravel()==0))]:
        j=np.argmin(np.where(mask,cost,np.inf))
        assert mask[j]
        print(label,z[j],ti[j]+epoch,b[j],cost[j])

