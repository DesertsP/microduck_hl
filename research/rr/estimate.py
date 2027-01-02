import numpy as np,json
d=np.load("runs/signals.npz");x=d['obs'][:,10:120];items=json.loads(str(d['items']))
idx=np.array([0,1,2,3,4,6,7,8,9,10,15,16,17,18,19])
X=np.c_[x[:,:,idx].mean(1),x[:,:,idx].std(1)]
valid=np.array([c[2]!='returnLight' and a['back_v']!=None for c,a in items])
wood=np.array([a['kind']!='mat' for c,a in items]);success=np.array([a['success'] for c,a in items])
v=np.array([a['back_v'] or 0 for c,a in items])
def fit(mask,t):
 m=X[mask].mean(0);s=X[mask].std(0);z=(X[mask]-m)/s
 w=np.linalg.solve(z.T@z+8*np.eye(len(idx)*2),z.T@(t[mask]-t[mask].mean()))/s
 return np.r_[t[mask].mean()-m@w,w]
def predict(w):return w[0]+X@w[1:]
if __name__=='__main__':
 ws=[fit(valid,wood.astype(float)),fit(valid&wood,v),fit(valid&~wood,v)]
 z,b,a=map(predict,ws)
 for mask in [valid&wood&success,valid&wood&~success,valid&~wood]:
  print(sum(mask),np.round(np.percentile(np.c_[z,b,a,v][mask],[0,10,50,90,100],axis=0),4))
 print('wood',[(t,sum(valid&wood&(z>.8)&(b>t)),sum(valid&wood&success&(z>.8)&(b>t))) for t in [-.01,-.007,-.005,-.003,0]])
 print('mat',[(t,sum(valid&~wood&(z<t)),sum(valid&wood&(z<t))) for t in [.1,.2,.3,.4,.5]])
 with open('rr/estimator.h','w') as f:
  print('static const int signals[15]={'+','.join(map(str,idx))+'};',file=f)
  for w,n in zip(ws,['firmness','hard_v','soft_v']):
   print('static const double '+n+'[31]={'+','.join(format(t,'.12g') for t in w)+'};',file=f)
