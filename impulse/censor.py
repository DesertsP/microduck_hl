"""Review missing tails. Never replaces the original walk score."""
from .suite import *
class HoldWalk(Lab):
    def __init__(self,src):
        super().__init__(source=src,full=False,walk=False)
        b=native.Sim(self.rt.physics,native.compile_text('held',engine(),True),native.shared_library())
        b.lib.observe.argtypes=[ct.c_void_p];b.lib.observe.restype=None
        b.lib.set_lab.argtypes=[ct.c_void_p]*4;b.lib.set_lab.restype=None
        self.sims['full']=b # same walk model, no chair() contact hull additions
def review(name):
    folder=OUT/name
    src=(folder/'source.c').read_bytes().decode()
    lab=Lab(source=src,full=False)
    held=HoldWalk(src);out=[]
    for c,r in read(name):
        a,b=r['walk_base'],r['walk_test']
        if a['fall']==b['fall'] and (a['refuse']>=0)==(b['refuse']>=0):continue
        if a['refuse']<0 and b['refuse']<0 and a['fall']:continue
        entry={'case':c}
        for actor in ['base','test']:
            z=r['walk_'+actor]
            y=lab.simulate(c,actor,'walk')[0]
            assert sha(y.tobytes())==z['hash']
            n=len(y)-int(z['refuse']>=0)
            u=held.simulate(c,actor,'full')[0]
            # Columns 94:96 are different diagnostics in the two engines.
            assert np.array_equal(y[:n,:94],u[:n,:94]),(c,actor,n)
            entry[actor]=dict(fall=z['fall'],refuse=z['refuse'],continued=first(u[:,15].astype(int)&2),
                              full=r['full_'+actor]['at5'],tilt=z['tilt'])
        out.append(entry)
    (folder/'tails.json').write_text(dump(out))
    new=[e for e in out if not e['base']['fall'] and e['test']['fall']]
    print('raw new / after same-engine continuation',len(new),sum(e['base']['continued']<0 for e in new))
if __name__=='__main__':review(sys.argv[1])

