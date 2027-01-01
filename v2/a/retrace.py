"""Replay a named, completed panel for newly added stop-cue observability."""
from .signature import *

if __name__=="__main__":
    name=sys.argv[1];inputs=sys.argv[2:]
    cases={}
    for ref in inputs:
        assert (OUT/ref/"complete.json").exists()
        for row in read(ref):
            if row['actor']!='code':continue
            assert key(row) not in cases
            cases[key(row)]=row['trajectory']
    run(name,{"code":None},list(cases),initializer=initialize,runner=watch,
        extra={'observer':sha(cue_rebound().encode()),'coefficients':load_fit().tolist(),'previous':inputs})
    for q in read(name):assert q['trajectory']==cases[key(q)],key(q)
    print('exact replays',len(cases))

