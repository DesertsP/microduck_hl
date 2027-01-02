/* Simulation adapter only. One rollout per process at a time. */
typedef int (*WalkFn)(const double*,double*,const double*,double*);
typedef int (*TaskFn)(const double*,double*,const double*,double*,int,int,int,int);
typedef int (*GuardFn)(const double*,double*,const double*,double*,int);
static struct {
    ManualSession ctx;
    int actor,t,slot;
    double *events,*log;
    WalkFn walk,nnseat;
    SeatStep seat;
    Transfer transfer;
    TaskFn frozen;
} b;
API void setup(int actor,double *events,double *log,WalkFn walk,WalkFn nnseat,
               SeatStep seat,Transfer transfer,TaskFn frozen){
    memset(&b,0,sizeof(b));
    b.actor=actor;b.events=events;b.log=log;b.walk=walk;b.nnseat=nnseat;
    b.seat=seat;b.transfer=transfer;b.frozen=frozen;
}
API int gate_only(Manual *m,const Pad *a,int inhibit){
    return pad_tick(m,a,inhibit);
}
API int trial(const double*p,double*s,const double*obs,double*u){
    int t=b.t++;
    double *e=b.events+12*t,*l=b.log+10*t;
    Pad a={20*(t+1),e[0],e[1],e[2],e[3],e[4],e[5],{e[6],e[7],e[8]}};
    int flags=e[9], press=e[10], rc=0;
    double o[61];memcpy(o,obs,sizeof(o));
    ManualSession *c=&b.ctx;
    if(b.actor==3){
        rc=manual_step(c,p,s,o,u,&a,flags,press,e[11],b.seat,b.transfer);
        b.slot=c->sitting;
    }else if(b.actor==2){
        /* Original task_r receives the actual sample number, even on repeats.
           Independent frozen seat, same handoff as chain.c. */
        if(press)b.slot=1;
        if(b.slot && c->seat[902]){
            if(!b.transfer(c->seat,s))return 2;
            s[3200]=1.;memcpy(s+3208,o+34,14*sizeof(double));
            s[3240]=s[3480]=0.;b.slot=0;
        }
        if(b.slot)rc=b.seat(p,c->seat,o,u,flags|128,1);
        else{
            int bits=MANUAL_R|PATH_R|OPEN_R;
            if(a.authorized && a.now_ms-a.sent_ms<100)bits|=CURRENT_R|VALID_R;
            if(a.stop)bits|=STOP_R;
            if(a.emergency)bits|=TAKEOVER_R;
            memcpy(o+48,a.twist,sizeof(a.twist));
            rc=b.frozen(p,s,o,u,flags,bits,a.owner,a.seq);
        }
    }else{
        /* A common transport for the two legacy velocity-only interfaces. */
        if(press)b.slot=1;
        if(b.slot>350)b.slot=0;
        if(pad_tick(&c->pad,&a,b.slot!=0))return 2;
        memcpy(o+48,c->pad.target,sizeof(c->pad.target));
        if(!b.slot && b.actor==1)rc=((GuardFn)b.walk)(p,s,o,u,flags);
        else if(!b.slot)rc=b.walk(p,s,o,u);
        else if(b.actor==1)rc=b.seat(p,c->seat,o,u,flags|128,1);
        else if(b.slot<=50)rc=b.walk(p,s,o,u);
        else{
            o[48]=b.slot<=150;
            rc=b.nnseat(p,c->seat,o,u);
        }
    }
    if(!b.slot && !rc)memcpy(l,b.actor<2?o+48:s+3613,3*sizeof(double));
    l[3]=rc;l[4]=s[0];l[5]=s[9];l[6]=b.slot!=0;
    l[7]=c->pad.armed;l[8]=s[3753];l[9]=s[3600];
    if(b.slot && b.actor<2)b.slot++;
    return rc;
}
