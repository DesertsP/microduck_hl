"""One candidate. Production interfaces only. The publisher and simulator are not linked."""
from .automation import auto
from .verify import release
from .contracts import contracts
from .faults import verify
from .recovery import tasks,batch
from .suite import *
def compose():
    s=auto(release(),[16.,.70,.50])
    # An early always-on target trim failed its veto panel. Keep the causal
    # estimator and the dead band but omit the rejected actuator path.
    i=s.index('    if(a[2]<=0.){\n        /* Dead band preserves G37')
    j=s.index('    double v[14],obs[61];',i)
    s=s[:i]+'    if(a[2]<=0.)return rc;\n'+s[j:]
    s=s.replace('API int candidate(','''/* Offline candidate. This simple callback has no permission to get up.
 * Use task_r with external health and clearance for the guarded workflow. */
API int candidate(''')
    return s
def confirm():
    code=compose()
    print(contracts(code),flush=True)
    batch('dress_task',code,tasks(8260000,1296),8)
    verify('dress_fault','dress_task',code)
    execute('dress',grid(8270000,864,[.17,.33,.48,.65]),['base','test','execution'],['full'],9,code)
if __name__=='__main__':confirm()

