"""Read paired results and show regressions against m02."""
from pathlib import Path
import json,gzip,statistics
rows=json.loads(gzip.decompress(Path(__file__).with_name('brake_results.json.gz').read_bytes()))['rows']
for group in ['dev','hold','stress','stop']:
    a=[x for x in rows if x['group']==group]
    b=[x['rows']['m02'] for x in a]
    print(group,len(a))
    for name in a[0]['rows']:
        q=[x['rows'][name] for x in a]
        data=[x for x in q if x['t']>=0]
        def mean(k):return round(statistics.mean(x[k] for x in data),1) if data else None
        print(name,'fall repeat newrepeat saved after hard fault wait clipped success lost newfall back travel',
              sum(x['fall']>=0 for x in q),sum(x['repeat'] for x in q),
              sum(x['repeat'] and not y['repeat'] for x,y in zip(q,b)),
              sum(not x['repeat'] and y['repeat'] for x,y in zip(q,b)),sum(x['after'] for x in q),
              sum(x['hard']>=0 for x in q),sum(x['fault']>=0 for x in q),sum(x['wait']>0 for x in q),
              sum(x['clip']>0 for x in q),sum(x['success'] for x in q),
              sum(y['success'] and not x['success'] for x,y in zip(q,b)),
              sum(x['fall']>=0 and y['fall']<0 for x,y in zip(q,b)),mean('back_deg'),mean('travel_mm'))
        if name in ['m02','m03']:
            print('reached, rec, >15cm, >=45back, stopped, wood/mat repeat, identical',
                  len(data),sum(x['rec']>=0 for x in q),sum(x['travel_mm']>150 for x in data),
                  sum(x['back_deg']>=45 for x in data),sum(x['stopped'] for x in q),
                  [sum(x['repeat'] and j['case'][2]==f for x,j in zip(q,a)) for f in ['wood','mat']],
                  sum(x['trajectory']==y['trajectory'] for x,y in zip(q,b)))
    new=[j['case'][0] for j in a if j['rows']['m03']['repeat'] and not j['rows']['m02']['repeat']]
    saved=[j['case'][0] for j in a if not j['rows']['m03']['repeat'] and j['rows']['m02']['repeat']]
    print('new repeats',new,'avoided repeats',saved)
