"""Only the 924-series supplementary failures. Replay each and its own no-push control."""
from .supplement import extra,check as check_archive,records
from .totals import *

def run():
    src=locked()
    lab=Lab(True,True,False,src)
    out=[]
    for j in range(3):
        path=extra.EXTRA/f'light{j}'
        check_archive(path,extra,src)
        for (c,rate,twice),values in records(path):
            c=tuple(c)
            for actor in ('test','execution'):
                b=values[actor]
                if not b['fall']:continue
                rows=[]
                for power in [0.,.14,.24,.34]:
                    case=(*c[:-1],power)
                    r=measurement.measure(case,lab.simulate(case,actor))
                    assert r['prefix']==b['prefix']
                    if power==c[-1]:
                        assert r['hash']==b['hash']
                        ref=r
                    rows.append(r)
                t=min(i for i in (ref['at']*4,ref['at5']) if i>=0)
                out.append(dict(seed=c[0],task=c[1],floor=c[2],onset=c[3]*.02,dir=c[4],wave=c[5],Ns=c[-1],
                    actor=actor,at=t*.005,brake=t>=1000,nominal=rows[0]['fall'],weak14=rows[1]['fall'],
                    weak24=rows[2]['fall'],fall34=rows[3]['fall'],passed34=rows[3]['success'],
                    before=ref['pre']['gain'],phase=ref['phase'],yaw400=ref['pre']['actual'][2],
                    slip=ref['slip'],hash=ref['hash']))
    writecsv(extra.EXTRA/'rare.csv',out)
    for key in ['test','execution']:
        for level in (.14,.24):
            z=[x for x in out if x['actor']==key and x['Ns']==level]
            print(key,level,len(z),{k:sum(x[k] for x in z) for k in ('brake','nominal','weak24','fall34','passed34')})
            if level==.14:print(z)
if __name__=='__main__':run()
