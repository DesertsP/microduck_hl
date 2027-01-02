"""Counterfactual branch at grant. The prefix owner is frozen soft in every arm."""
from .lab import *
from sim import native
original=j.extended
def fork_engine():
    src=original().replace('API int rollout(','''
static Controller prefix_act,teacher_act;
static int branch;
API void fork_config(Controller prefix,Controller teacher,int arm){
    prefix_act=prefix;teacher_act=teacher;branch=arm;
}
API int rollout(''')
    src=src.replace('int refused=act(par,state,obs,o+50);','''
    int teacher=branch==2 && t>=onset+70;
    int refused;
    if(branch && t<onset+70)refused=prefix_act(par,state,obs,o+50);
    else if(teacher){
        double obs_t[61];memcpy(obs_t,obs,sizeof(obs_t));
        for(int jj=51;jj<61;jj++)obs_t[jj]=0.;
        refused=teacher_act(par,state,obs_t,o+50);
    }else refused=act(par,state,obs,o+50);
''')
    src=src.replace('double a=t?(i>=5&&i<=8?c->head:c->legs):1.;','double a=teacher?(i>=5&&i<=8?.5:.7):t?(i>=5&&i<=8?c->head:c->legs):1.;')
    src=src.replace('if(actor_id==1)applied=', 'if(actor_id==1 && !(branch==2 && t>=onset+70))applied=')
    src=src.replace('if(actor_id!=2 && state[3600]', 'if(!(branch==2 && t>=onset+70) && actor_id!=2 && state[3600]')
    return src
def boot():
    global dll,config
    j.extended=fork_engine
    setup()
    dll=ct.CDLL(str(native.compile_text('impulse',(j.FROZEN/'controller.c').read_text()+j.WRAP)))
    dll.tune.argtypes=[ct.c_void_p];dll.tune.restype=None
    dll.tune(j.lab.gains.ctypes.data)
    config=j.lab.sims['full'].lib.fork_config
    config.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_int];config.restype=None
def run(item):
    job,ks=item
    at=job[0][3]+70
    result=[]
    for i,k in enumerate(ks+[initial]):
        mode=2 if i==len(ks) else 1
        config(dll.long_soft,j.lab.policies['execution'],mode)
        setp(k)
        r,y,z,l,q,s=j.trial(job,'test',True)
        if l[at-1,0]!=1 or r['fall']<0 or r['fall']>=at:return None
        if result:assert r['pre']==result[0]['pre']
        r['branch_ns']=float(.005*z[at:,:,0].sum())
        r['seconds']=(r['stable']-at)*.02 if r['stable']>=at else None
        if mode==2:
            for t in ('ready','detected','authorized','attempt','blocked','reason'):r[t]=None
        result.append(r)
    return result
if __name__=='__main__':
    boot()
    for job in cohort(111050000,8)[:8]:
        r=run((job,[[-1]+initial[1:],initial]))
        if r:print([(a['seconds'],a['relapse'],a['served'])for a in r])

