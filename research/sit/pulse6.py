from .dist6 import *
def pulse():
    xy,rows,x=data()
    tables=[]
    for m in [(x<-15)&(x>-30)&(xy[:,0,20,1]>-.8),(x<-15)&(x>-30)&(xy[:,0,20,1]<=-.8)]:
        m &= np.array([bool(g['20'][1]) for k,g in rows])
        d=xy[m,2,20:36,48:]-xy[m,0,20:36,48:]
        tables.append(np.median(np.concatenate([.5*(d[:,:,2:5]-d[:,:,11:14]),d[:,:,5:6]],axis=2),axis=0))
    emit=json.dumps(np.array(tables).round(5).tolist()).replace('[','{').replace(']','}')
    c=(HERE/'dist6.c').read_text()
    return base()+'static const double pulse[2][16][4]='+emit+';\n'+c[:c.index('        s[920]')]+'''
        if(x< -gains[0])s[920]=o[1]<-.8?2:1;
    }
    if(!s[920]||j>=43)return rc;
    for(int i=0;i<4;i++){
        double*v=s+921+i;
        double a=j<36?pulse[(int)s[920]-1][j-20][i]*gains[i+1]:0.;
        *v+=clip1(a-*v,.105);
        if(i==3)u[5]+=*v;else {u[2+i]+=*v;u[11+i]-=*v;}
    }
    '''+c[c.index('s[984]++;'):]
if __name__=='__main__':
    xy,rows,x=data()
    keys=[tuple(k) for i,(k,g) in enumerate(rows) if -35<x[i]<-14 and (g['parent'][0] or i%5==0)]
    cfg=controls()
    rng=np.random.default_rng(101)
    for i in range(64):
        cfg[f'p{i}']=[14,*np.round(rng.uniform([-.3,-.3,-.3,-.4],[1.45,1.45,1.4,1.5]),3),1]
    cfg['median']=[14,1,1,1,1,1]
    print(len(keys),flush=True)
    launch('pulse6',keys,cfg,pulse(),16,'unified')
