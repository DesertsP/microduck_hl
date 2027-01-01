"""Development comparisons: self-generated histories and teacher queries are separate."""
from .suite import *
from collections import Counter
def compare():
    rows=read('teacher')
    corrected={tuple(c):z for c,z in read('teacher_deadline')}
    rows=[(c,corrected.get(tuple(c),z)) for c,z in rows]
    agents=['base','code','export','execution']
    def group(part):
        out={}
        for agent in agents:
            a=[z['full_'+agent] for c,z in part];b=[z['full_base'] for c,z in part]
            n=[y['peaks'][0] for x,y in zip(b,a) if x['fall'] and y['fall']]
            out[agent]=dict(n=len(part),fall=sum(u['fall'] for u in a),success=sum(u['success'] for u in a),
                 head=sum(u['first_head']>=0 for u in a),safe=sum(x['fall'] and not y['fall'] for x,y in zip(b,a)),
                 lost=sum(not x['fall'] and y['fall'] for x,y in zip(b,a)),valid=sum(x['fall'] and y['success'] for x,y in zip(b,a)),
                 steps=round(float(np.mean([u['steps'] for u in a])),3),mutual_head=np.round(np.percentile(n,[50,95]),2).tolist() if n else [])
        return out
    report={'all':group(rows)}
    for j in [1,2,5,6]:
        for v in sorted({c[j] for c,z in rows}):
            report[str(v)]=group([(c,z) for c,z in rows if c[j]==v])
    for k in ['left','right','transfer','both','early']:
        sub=[(c,z) for c,z in rows if z['full_base']['phase']==k]
        if sub:report[k]=group(sub)
    (OUT/'teacher/summary.json').write_text(json.dumps(report,indent=2))
    print(report['all'])
    for name in TASKS:print(name,[(r['fall'],r['success']) for r in report[name].values()])

def startup():
    global scene
    scene=Lab(True,walk=False)
def pair(item):
    index,case,rows=item
    m=[]
    for actor in ['base','export','execution']:
        y,z,aux,s,x,seg,off=scene.simulate(case,actor)
        assert sha(y.tobytes())==rows['full_'+actor]['hash']
        t=case[3];sl=slice(t-5,t+45)
        m.append(np.c_[y[sl,16:50],y[sl,50:64],y[sl,64:78],y[sl,:9],z[sl,-1,12:16],y[sl,15]])
    return index,np.asarray(m,'f')
def matched():
    rows=read('teacher')
    corrected={tuple(c):z for c,z in read('teacher_deadline')}
    rows=[(c,corrected.get(tuple(c),z)) for c,z in rows]
    selected=[]
    for i,(c,z) in enumerate(rows):
        a,b=z['full_base'],z['full_execution']
        if c[-1] and (a['fall']!=b['fall'] or i%13==0):
            selected.append((i,c,z))
    with ProcessPoolExecutor(6,initializer=startup) as p:
        ids,frames=zip(*p.map(pair,selected,chunksize=5))
    np.savez_compressed(ROOT/'runs/impulse/matched.npz',ids=ids,frames=frames)
    d=np.stack(frames)
    good=np.array([rows[i][1]['full_base']['fall'] and not rows[i][1]['full_execution']['fall'] for i in ids])
    wrong=np.array([not rows[i][1]['full_base']['fall'] and rows[i][1]['full_execution']['fall'] for i in ids])
    result={}
    for name,mask in [('rescue',good),('loss',wrong),('similar',~(good|wrong))]:
        if not mask.any():continue
        z=d[mask]
        # Frame 5 is beginning of push. World positions from the last substep.
        delta=z[:,:,5:20,71:75]-z[:,:,4:5,71:75]
        stride=np.linalg.norm(delta.reshape(len(z),3,15,2,2),axis=-1).max((2,3))
        result[name]=dict(n=int(mask.sum()),stride_mm=np.round(np.median(stride,axis=0)*1000,2).tolist(),
            gyro95=np.round(np.percentile(np.linalg.norm(z[:,:,5:20,:2],axis=-1),95,axis=(0,2)),3).tolist(),
            knee_mean=np.round(np.mean(abs(z[:,:,5:20,34+3]-z[:,:,5:20,34+12]),axis=(0,2)),3).tolist(),
            peak_tilt_sine=np.round(np.median(np.linalg.norm(z[:,:,5:20,3:5],axis=-1).max(2),axis=0),4).tolist())
    (OUT/'teacher/matching.json').write_text(json.dumps(result,indent=2))
    print(result)
if __name__=='__main__':compare();matched()


