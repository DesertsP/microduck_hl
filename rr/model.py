import numpy as np,json
f=np.load('runs/new.npz');x=f['obs'];items=json.loads(str(f['items']))
ok=np.array([a['success'] for c,a in items])
sign=np.array([np.sign(a['fall_pitch'] or 0) for c,a in items])
end=np.array([a['rejected'] or 200 for c,a in items])
def fit(j,s):
 z=x[:,j-7:j+1].mean(1)
 v=np.c_[z[:,3],z[:,1],z[:,8]-z[:,17],z[:,9]-z[:,18],z[:,10]-z[:,19],z[:,22]-z[:,31],z[:,23]-z[:,32],z[:,24]-z[:,33]]
 q=v[ok];a=v[(sign==s)&(end>j+6)]
 w=np.linalg.solve(np.cov(q.T)+np.diag(q.var(0))*.06,a.mean(0)-q.mean(0))
 w/=abs(w[0])
 threshold=q.mean(0)@w+(max(q@w)-q.mean(0)@w)*1.12
 return (v@w>threshold)&(end>j),w,threshold
if __name__=='__main__':
 for s in [-1,1]:
  print(s,sorted(end[sign==s].tolist()))
  for j in range(16,101,4):
   if not np.any((sign==s)&(end>j+6)):break
   hit,w,t=fit(j,s)
   if hit.any(): print(j,sum(hit),sum(hit&(sign==s)&(end>=j+20)),np.round(w[:3],3))
