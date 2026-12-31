"""Build a distinct motor stress engine. Never change the registered source."""

import ctypes as ct
import os

from .build import CACHE, compile_c
from .simulator import HERE, Sim

HOOK = r"""
/* Worker-local. The evaluation driver binds fresh arrays each rollout.
   Controller ABI unchanged. No extra input to the policy. */
static const double *ax,*mod,*fault;
static double *health,heat[14];
static int tick;
API void attach(const double*a,const double*m,const double*f,double*h){
    int i;
    ax=a;mod=m;fault=f;health=h;
    for(i=0;i<14;i++)heat[i]=m[6];
}
"""

POWER = r"""
  double sec=d->time;
  double bas=c->voltage;
  if(mod[0]>0.){
    double r=sec/mod[0];
    if(r>1.)r=1.;
    bas=bas+r*(mod[1]-bas);
  }
  double vin=bas-c->drop*sum;
  double *logrow=health+tick*32;
  logrow[0]=bas;
  logrow[1]=vin;
  if(vin<mod[2]){vin=mod[2];logrow[3]+=1.;}
  logrow[2]=vin;
"""

MOTOR = r"""
    /* stall torque scales as K/R, no-load speed as 1/K */
    double loss=0.;
    if(mod[4]>0.){
      double a=heat[i];
      if(mod[5]>0.)a+=sec/mod[5];
      if(a>1.)a=1.;
      loss=ax[56+i]*a;
    }
    double rate=ax[14+i];
    double kt=p[11]/rate;
    double R=p[12]/(rate*ax[i]*(1.-loss));
    d->ctrl[i]=kt*(vin*pwm-kt*v)/R;
    double effort=d->ctrl[i]/mod[7];
    if(mod[4]>0.)heat[i]+=(effort*effort-heat[i])*(m->opt.timestep/mod[4]);
    logrow[4+i]=loss;
    logrow[18+i]+=d->ctrl[i]*d->ctrl[i]/c->ticks;
"""

SETUP = r"""
  double last[14],cmd[14];
  for(i=0;i<16;i++)memcpy(queue[i],goal,sizeof(goal));
  memcpy(last,goal,sizeof(goal));
"""
QUEUE = r"""
    tick=t;
    for(i=0;i<14;i++){
      double f=fault[14*t+i];
      cmd[i]=f<0.?last[i]:o[78+i];
      last[i]=cmd[i];
    }
    for(k=0;k<(int)c->ticks;k++){
      for(i=0;i<14;i++){
        int extra=(int)fault[t*14+i];
        if(extra<0)extra=0;
        int length=lag+(int)ax[42+i]+extra;
        if(length<1 || length>15)return -2;
        double delayed=queue[(idx+16-length)%16][i];
        goal[i]+=clamp(delayed-goal[i],-limit,limit);
      }
      memcpy(queue[idx],cmd,sizeof(goal));
      idx=(idx+1)%16;
"""


def source():
    text = (HERE / "engine.c").read_text()

    def change(a, b):
        nonlocal text
        if text.count(a) != 1:
            raise RuntimeError(a)
        text = text.replace(a, b)

    def substitute(a, b, body):
        change(text[text.index(a) : text.index(b, text.index(a))], body)

    change("API int inspect(", HOOK + "\nAPI int inspect(")
    substitute("  double vin=c->voltage", "  for(i=0;i<14;i++){", POWER)
    change("    d->ctrl[i]=p[11]*(vin*pwm-p[11]*v)/p[12];", MOTOR)
    change(")*c->kp*.166*p[0]", ")*c->kp*.166*p[0]*ax[28+i]")
    change("-c->home[i]+c->bias[i]", "-c->home[i]-ax[70+i]+c->bias[i]")
    change(
        "double u=c->home[i]+c->scale*raw;",
        "double u=c->home[i]+c->scale*raw+ax[70+i];",
    )
    change("  for(i=0;i<lag;i++)memcpy(queue[i],goal,sizeof(goal));", SETUP)
    substitute(
        "    for(k=0;k<(int)c->ticks;k++){", "      dynamics(m,d,c,goal);", QUEUE
    )
    return text


def compile_engine():
    import hashlib

    content = source().encode()
    CACHE.mkdir(exist_ok=True, parents=True)
    path = CACHE / ("drive-" + hashlib.sha256(content).hexdigest()[:16] + ".c")
    if not path.exists():
        tmp = path.with_suffix(f".{os.getpid()}.tmp")
        tmp.write_bytes(content)
        try:
            tmp.rename(path)
        except FileExistsError:
            tmp.unlink()
    return compile_c(path, True)


class Bench(Sim):
    def __init__(self):
        super().__init__(compile_engine())
        self.lib.attach.argtypes = [ct.c_void_p] * 4
        self.lib.attach.restype = None

    def bind(self, ax, model, faults, health):
        for a in (ax, model, faults, health):
            assert a.flags.c_contiguous and a.dtype.name == "float64"
        assert (
            ax.shape == (6, 14)
            and model.shape == (8,)
            and faults.shape[1] == 14
            and health.shape == (len(faults), 32)
        )
        self.attached = (ax, model, faults, health)
        self.lib.attach(*(x.ctypes.data for x in self.attached))
