from .v5 import *
def kind(n):
    return render().replace('j>=18 && j<=38 && x>9.',{
        2:'j>=90 && j<=150 && x>14.',
        3:'j>=22 && j<=40 && x< -16.'}[n]).replace('||x<2.', '||x<5.' if n==2 else '||x> -7.')
if __name__=='__main__':
    rows,x,t,a=dev()
    rng=np.random.default_rng(203)
    for n,name in [(2,'late5'),(3,'rear5')]:
        ix=(x[:,90:151].max(1)>14) if n==2 else (x[:,22:41].min(1)<-16)
        pos=np.where(ix&(a==0))[0]
        ix[pos]=False
        ix[pos[::max(1,len(pos)//9)]]=True
        keys=[tuple(k) for i,(k,g) in enumerate(rows) if ix[i] and (t[i]>=(90 if n==2 else 22) or a[i]==0)]
        cfg={'stock':[0]*6,'parent':[0,0,0,0,0,-1]}
        for i in range(70):
            lo,hi=([-.26,-.25,-.22,-.35],[.2,.3,.4,.28]) if n==2 else ([-.18,-.32,-.32,-.4],[.34,.22,.24,.43])
            cfg[f'r{i}']=[*np.round(rng.uniform(lo,hi),3),int(rng.choice([6,10,15,24])),n]
        launch(name,keys,cfg,kind(n),15,'unified')
