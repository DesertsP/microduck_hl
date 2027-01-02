"""Development-only return-guard sensitivity across complete previous panels."""
from .delivery import *
from .braking import run
from .resume_search import meets
def guard(src,mode=None):
    knob='extra_r' if mode is None else str(float(mode))
    if mode is None:
        src=src.replace('static int step_r(','''static double extra_r;
API void parameter_r(double k){extra_r=k;}
static int step_r(''')
    return src.replace('    if(brake)idle=1;',f'''    if(brake)idle=1;
    int returning=s[3600]==3. && {knob}>=0.;
    if(returning && {knob}>=2.)idle=1;''').replace(
    '    if(s[3600]==3.)threshold=1.5;',f'''    if(s[3600]==3.)threshold=1.5;
    if(returning)threshold={knob};''').replace('brake?(-1.0):k[23]',f'brake?(-1.0):returning?{knob}-3.:k[23]').replace('m>k[0] && vote>threshold','m>(returning?0.:k[0]) && vote>threshold')
def panels():
    # Same pre-ready behavior for these versions. Newest case per machine only.
    rows=read('dress_task')+read('validate_return')+read('link')
    return [(c,k) for c,k,f,r in rows if r['test']['walk']>=0]
if __name__=='__main__':
    src=guard(compose())
    assert 'if(returning)threshold=' in src
    run('handoff',panels(),[-1.,.25,2.5,3.5],src,8)

