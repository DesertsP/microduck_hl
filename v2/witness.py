"""Cross-version counterexamples on development cases only.

Pick every observed loss of an original pass, added hard failure, or protection
violation from named prequalification panels. A small fixed A-route stress
reproduction is also included. This is neither a random panel nor a proxy for
the held-out scores. Never extend this set using a frozen evaluation result.
"""
import argparse, json
from pathlib import Path
from . import trial as t,check
def select():
    # Additional case: A63 crested too late on a development stop in A64.
    keys={False:{(9626028,'short20','mat','base')},True:set()}
    for family in ('pre24','pre26','pre29','pre31'):
        for group in (['stresses','forward'] if family=='pre26' else ['stresses','forward','main']):
            p=t.ROOT/'v2/evidence'/(family+'_'+group)
            d,g,c=check.read(p)
            check.require(d['stage']=='development','development only')
            for actor,k in d['variants'].items():
                if k is None:continue
                result=check.audit(g,actor)
                for x in result['errors']:keys[d['extended']].add(tuple(x['case']))
    return keys

def test(folder,tag,subjects,workers,entry='v2.witness'):
    frozen=folder/'freeze.json'
    if frozen.exists():raise ValueError('no frozen controllers')
    source=(folder/'source.c').read_text('utf8')
    meta=json.loads((folder/'proposal.json').read_bytes())
    k=json.loads((folder/'knobs.json').read_bytes())
    check.require(set(k)=={meta['actor']} and meta['source']==t.sha(source.encode()) and meta['stage']=='development','proposal')
    actor=meta['actor']
    for ext,bundle in subjects.items():
        name=tag+'_'+actor+('_extras' if ext else '_short')
        path=t.begin(name,sorted(bundle),dict(code=None,**k),source,workers,None,ext,
            args=[entry,tag,actor]+(['--workers',workers] if entry=='v2.witness' else []))
        d,g,c=check.read(path)
        a=check.audit(g,actor)
        print(name,a['counts'],a['errors'],flush=True)

def main():
    p=argparse.ArgumentParser()
    p.add_argument('tag')
    p.add_argument('actors',nargs='+')
    p.add_argument('--workers',type=int,default=2)
    a=p.parse_args()
    subjects=select()
    print('Development counterexamples', {k:len(v) for k,v in subjects.items()},flush=True)
    for actor in a.actors:
        test(t.OUT/'proposals'/actor,a.tag,subjects,a.workers)
if __name__=='__main__':main()
