"""Final comparisons only. Keep machine-cluster bootstrap and separate panels."""
from .portable import validate,payload,part,DIR,PUB
from collections import defaultdict,Counter
import json,sys
import numpy as np
def summarize(rows):
    from q13.summary import contrast
    result=contrast(rows,'locked')
    bins=defaultdict(list)
    for k,g in rows:
        s=g['student']
        for group in (k[4],k[3]+'_'+str(k[5]),'wait'+str(k[1]),'lag'+str(s['lag'])+'_imu'+str(s['imu'])):
            bins[group].append(g)
        if len(k)==9:
            phase=sum(k[7]>=i for i in [35,61,101,151,184])
            bins['phase'+str(phase)].append(g)
            bins['force'+str(abs(k[-1]))].append(g)
        if len(k)==11:bins['next'+str(k[9])+'_'+str(k[10])].append(g)
    details={}
    for group,bag in bins.items():
        d=dict(n=len(bag))
        for name in bag[0]:
            d[name]=[sum(g[name]['fall']for g in bag),sum(g[name]['done']for g in bag)]
        d['new']=sum(not g['student']['fall'] and g['locked']['fall']for g in bag)
        d['lost']=sum(g['student']['done']and not g['locked']['done']for g in bag)
        d['saved']=sum(g['student']['fall']and not g['locked']['fall']for g in bag)
        details[group]=d
    result['groups']=details
    for name,d in result['actors'].items():
        z=[g[name]for k,g in rows]
        d['early_refusal']=sum(bool(x['refused'])and not x['fall']for x in z)
        d['lim']=sum('limit'in x['hard']for x in z)
        if 'tilt_peak'in z[0]:
            d['late']=[sum(bool(x['fall'])and x['tick']>=t for x in z)for t in (300,500)]
            d['peak95']=np.percentile([x['tilt_peak']for x in z],95,axis=0).round(3).tolist()
        if 'response'in z[0]:
            d['commands']={}
            for v in [.16,.09,1.,-.12]:
                a=[g[name]for k,g in rows if k[10]==v]
                d['commands'][str(v)]=[len(a),sum(x['fall']for x in a),sum(x['response']>0 and not x['fall']for x in a),
                    round(float(np.median([x['response']for x in a])),5)]
    return result
def main(tags):
    info,_=payload()
    for tag in tags:
        groups=defaultdict(list)
        for k,g in validate(tag,info):
            groups[part(k) if tag.startswith('final_') else 'all'].append((k,g))
        out={}
        for group,rows in groups.items():
            a=summarize(rows)
            print(tag,group,a['n'],[(x['fall'],x['done']) for x in a['actors'].values()],a['pairs']['student'],flush=True)
            out[group]=a
        with (DIR/(tag+'.json')).open('x') as f:json.dump(out,f,indent=1)
if __name__=='__main__':main(sys.argv[1:])
