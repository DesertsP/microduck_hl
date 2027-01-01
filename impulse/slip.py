"""Attribute new loaded-sole slide thresholds to before/after first fall."""
from .experiments import *
from collections import Counter
def analyze(name):
    rows=read(name)
    init_lab((OUT/name/'source.c').read_bytes().decode())
    from .experiments import scene
    counters={}
    for c,r in rows:
        k,b,z=r['cfg'],r['base'],r['test']
        key=str(k)
        if key not in counters:counters[key]=Counter()
        a=counters[key]
        new=set(z['hard'])-set(b['hard'])
        a.update(new)
        if 'slide' not in new:continue
        cfg=np.zeros(64);cfg[:len(k)]=k
        scene.dll.configure_r(cfg.ctypes.data)
        y=scene.simulate(c,'test')[0]
        assert sha(y.tobytes())==z['hash']
        n=z['at']
        a['baseline_fell']+=int(b['fall'])
        a['test_fell']+=int(z['fall'])
        if n<0:a['no_fall']+=1
        elif sliding(y[:n])>.05:a['before']+=1
        else:a['during_or_after']+=1
    for k,v in counters.items():print(k,v)
    (OUT/name/'slide.json').write_text(dump(counters))
if __name__=='__main__':analyze('timing')

