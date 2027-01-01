"""One independently located late-stop counterexample. No held-out cases."""
from . import trial as t,check
import sys,json

def main(tag,actors):
    for a in actors:
        q=t.OUT/'proposals'/a
        source=(q/'source.c').read_text('utf8')
        params=json.loads((q/'knobs.json').read_bytes())
        assert list(params)==[a]
        p=t.begin(tag+'_'+a,[(9626950,'short14','splitR','base')],
            {'code':None,**params},source,1,args=['v2.edge',tag,a])
        _,g,_=check.read(p)
        print(a,check.audit(g,a)['errors'],flush=True)
if __name__=='__main__':main(sys.argv[1],sys.argv[2:])
