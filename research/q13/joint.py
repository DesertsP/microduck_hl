"""Offline composition. Keep q13 unified transfer guard and fixed gains."""
from .candidate import ROOT, HERE, build, sha
from impulse import suite as S
import json

def source():
    lock=json.loads((ROOT/'impulse/frozen/lock.json').read_bytes())
    src=(ROOT/'impulse/frozen/impulse.c').read_text()
    base=S.parent()
    assert src.startswith(base) and sha(src)==lock['controller']=='6432de7fb28091ea052fed072787d78f232ae82f9b672eaf8ce325c86d860dfe'
    assert S.sha((S.native.PKG/'constants.bin').read_bytes())==lock['constants']
    assert S.sha(S.MODEL.read_bytes())==lock['execution']
    assert lock['gains']==S.LOCK['sources']['merged'][1]==json.loads(
        (ROOT/'v2/g37/unified/lock.json').read_bytes())['sources']['merged'][1]
    # No second parent. control() dispatches through q13 duck_step(HEALTH).
    return build()+'''
API int adaptive(const double*p,double*s,const double*o,double*u){
    return control(p,s,o,u);
}
'''+src[len(base):]

def lab_source():
    # Lab calls tune with the verified identical constants already baked into q13.
    return source()+'\nAPI void tune(const double*k){}\n'

if __name__=='__main__':
    print(sha(source()),flush=True)
    S.OUT=ROOT/'local'
    S.OUT.mkdir(exist_ok=True)
    S.execute('joint01',S.grid(9462000,432,[.24,.44]),['base','test','execution'],
              ['walk','full'],8,lab_source())
