from .integrate import *
from .braking import run
from .resume_search import meets
def return_gate(src,v=None):
    lab=v is None
    if lab:
        src=src.replace('static int step_r(','''static double gate_r;
API void parameter_r(double x){gate_r=x;}
static int step_r(''')
    g='gate_r' if lab else str(float(v))
    return src.replace('    double threshold=k[1]+k[14+sector];',
            f'''    double threshold=k[1]+k[14+sector];
    /* Resuming a task after a fall leaves little margin for another loss. */
    if(s[3600]==3.)threshold={g};''')
def research():
    a=read('link')
    todo=[(c,k) for c,k,f,r in a if r['test']['walk']>=0]
    # Oversample incomplete continuations; evaluate the full batch separately.
    part=[(c,k) for c,k,f,r in a if r['test']['walk']>=0 and (not meets(c,k,r['test']) or c[0]%5==0)]
    run('return_gate',part,[.25,.7,1.,1.5,2.,2.5,3.],return_gate(draft()),6)
    run('return_all',todo,[.7,1.5,2.5],return_gate(draft()),7)
if __name__=='__main__':research()

