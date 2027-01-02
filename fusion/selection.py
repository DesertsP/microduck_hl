from .events import *
def panels(base,blind=False):
    assert base==113000000 if blind else base in (112000000,112200000)
    shortcases=j.plan(base,1296) if blind else j.grid(base,432,j.LEVELS)
    lifetimes=[]
    for i in range(2 if blind else 1):
        for t in j.schedule(base+10000+i*500):
            if t[-1] in ('live','again'):lifetimes.append(t)
            if t[-1]=='again':lifetimes.extend([t[:2]+('halt',),t[:2]+('cancel',)])
            if t[-1] in ('fault','denied','blocked') or (t[-1]=='stop' and t[0][0]%9==1):lifetimes.append(t)
    sit=list(b.C.disturbances(base+30000,192 if blind else 48))+list(b.design(base+40000,96 if blind else 24))
    return {t:[(t,c) for c in cases] for t,cases in [('long',lifetimes),('seat',sit),('short',shortcases)]}
def shortlist():
    # Entire parameter vectors are reevaluated together on unseen machines.
    ks=[SOFT,anchor()]
    for n in [0,3]:
        k=anchor();k[27]=n;ks.append(k)
    for tag,count in [('joint02',7),('joint01',2)]:
        for k in rank(out/(tag+'.jsonl'))[:count]:
            if list(k) not in ks:ks.append(k)
    for d in [dict(delay=6),dict(delay=25),dict(delay=40),dict(delay=12)]:
        k=anchor();k[9]=d['delay']
        if k[9]==12:k[3]=.3;k[4]=.5;k[5]=.08
        ks.append(k)
    return ks
def avg(a):return sum(a)/len(a) if len(a) else None
def aggregate(folder):
    arms=json.loads((folder/'arms.json').read_text())
    base=arms['ks']
    a=[{} for k in base]
    for name in ['long','seat','short']:
        records=list(read(folder,name))
        for i,v in enumerate(a):
            if name=='long':
                allrows=[(job[1][-1],r[i])for job,r in records if r[i]['north']!=None]
                m=[r for t,r in allrows]
                f=[r for t,r in allrows if r['fall']>=0 and t!='again']
                allf=[r for t,r in allrows if r['fall']>=0]
                continuation=[r['continued'] for r in m if r['continued']!=None]
                v.update(north=avg([r['north'] for r in m]),resume=avg(continuation),
                    up=avg([r['stable']>=0 for r in allf]),repeat=avg([r['relapse']>=0 for r in f if r['stable']>=0]),
                    repeat_n=sum(r['relapse']>=0 for r in f),replay=sum(r['replay'] for r in m),
                    h95=j.median([r['peaks'][0]for r in m],95),t95=j.median([r['peaks'][2]for r in m],95),
                    head=j.median([r['head_ns']for r in allf]),
                    seconds=j.median([(r['stable']-r['fall'])*.02 if r['stable']>=0 else 24 for r in allf]))
            elif name=='seat':
                v.update(chair=avg([r[i]['done']for job,r in records]),seatfall=avg([r[i]['fall'] for job,r in records]))
            else:
                chosen=[r[i]for job,r in records if job[1][1] in j.TASKS[1:-1] and job[1][-1]>0]
                v.update(fall=avg([r['fall']for r in chosen]),strict=avg([r['success']for r in chosen]))
    ref=a[0]
    for v in a:
        v['gates']=[v['replay'],max(0,v['repeat']-ref['repeat']),max(0,.995-v['up']),
          max(0,v['fall']-ref['fall']-.005),max(0,v['h95']/ref['h95']-1.05),
          max(0,v['t95']/ref['t95']-1.10),max(0,ref['chair']-v['chair']-.01),max(0,.99-v['resume'])]
        v['rank']=v['gates']+[-v['north'],v['head'],v['seconds']]
    win=min(range(1,len(a)),key=lambda i:a[i]['rank'])
    return dict(winner=win,values=a,k=base[win])
def screen():
    sys.path.insert(0,str(root.parent))
    folder=out/'screen';folder.mkdir()
    ks=shortlist()
    (folder/'arms.json').write_text(json.dumps(dict(ks=ks)))
    print('arms',len(ks),flush=True)
    with ProcessPoolExecutor(12,initializer=start_score) as pool:
        for n,rows in panels(112000000).items():
            dump_rows(folder,n,pool,rows,ks)
    a=aggregate(folder)
    (folder/'decision.json').write_text(json.dumps(a,indent=2))
    print('winner',a['winner'],a['values'][a['winner']],flush=True)
if __name__=='__main__':screen()


