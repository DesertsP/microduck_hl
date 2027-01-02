/* Append to verified frozen walk.c. One zero-initialized context per robot.
   seq and sent_ms are from the last real sample, never the policy tick.
   sent_ms uses the same trusted monotonic timebase as now_ms. */
typedef struct {
    long long now_ms, sent_ms, seq;
    int owner, authorized, stop, emergency;
    double twist[3];
} Pad;
typedef struct {
    long long clock, sent, seq, barrier;
    int owner, armed, fault;
    double target[3];
} Manual;

static void disarm(Manual *m, long long now){
    m->armed=0;
    m->barrier=now;
    memset(m->target,0,sizeof(m->target));
}
static int centered(const double *v){
    return fabs(v[0])<=.02 && fabs(v[1])<=.02 && fabs(v[2])<=.06;
}
/* An accepted neutral sample after a stop is required before motion.
   The upstream deadman and owner lease can always expire earlier. */
static int pad_tick(Manual *m,const Pad *a,int inhibit){
    if(m->fault || a->emergency || a->now_ms<m->clock ||
       a->sent_ms<0 || a->sent_ms>a->now_ms || a->seq<0){
        m->fault=1; return FAULT_NO_WRITE;
    }
    m->clock=a->now_ms;
    if(!a->authorized || a->stop || a->owner<=0){
        disarm(m,m->clock); return APPLIED;
    }
    if(inhibit){
        disarm(m,m->clock);
        /* During an exclusive action only a live owner can renew the lease. */
        if(a->owner==m->owner && a->seq>m->seq && a->sent_ms>=m->sent &&
           m->clock-a->sent_ms<100){
            m->seq=a->seq;
            m->sent=a->sent_ms;
        }
        return APPLIED;
    }
    if(m->owner!=a->owner){
        if(m->owner)disarm(m,m->clock);
        m->owner=a->owner; m->seq=m->sent=0;
    }
    int fresh=a->seq>m->seq && a->sent_ms>=m->sent && m->clock-a->sent_ms<100;
    /* At the deadline a new sample may replace the old one atomically. */
    long long age=m->clock-m->sent;
    if(m->armed && (age>100 || (age==100 && !fresh)))disarm(m,m->clock);
    if(!fresh)return APPLIED;
    m->seq=a->seq; m->sent=a->sent_ms;
    for(int i=0;i<3;i++)if(!valid_number(a->twist[i])){
        m->fault=1; return FAULT_NO_WRITE;
    }
    if(fabs(a->twist[0])>.300001 || fabs(a->twist[1])>.180001 || fabs(a->twist[2])>1.300001){
        m->fault=1; return FAULT_NO_WRITE;
    }
    if(!m->armed && a->sent_ms>m->barrier && centered(a->twist))m->armed=1;
    if(m->armed){
        if(centered(a->twist))memset(m->target,0,sizeof(m->target));
        else memcpy(m->target,a->twist,sizeof(m->target));
    }
    return APPLIED;
}

typedef int (*SeatStep)(const double*,double*,const double*,double*,int,int);
typedef int (*Transfer)(const double*,double*);
typedef struct {
    Manual pad;
    double seat[4096];
    int sitting, previous_button, recovered;
} ManualSession;

/* seat_permission is the independent posture-slot grant, maintained through
   handoff. flags supplies health and separate rise/clearance grants. */
API int manual_step(ManualSession *ctx,const double *p,double *s,const double *obs,
                    double *u,const Pad *a,int flags,int button,int seat_permission,
                    SeatStep seat,Transfer transfer){
    Manual *m=&ctx->pad;
    double o[61];
    if(s[0]==LOCKOUT || s[3600]==BLOCKED_R)return FAULT_NO_WRITE;
    if(flags<0 || flags>127 || !check_input(obs,flags))return block_r(s,30);
    int down=s[0]==FALLEN || s[0]==RISE || s[0]==NEUTRAL || s[0]==RECOVERED;
    if(pad_tick(m,a,down || ctx->sitting))return block_r(s,31);
    memcpy(o,obs,sizeof(o));
    memcpy(o+48,m->target,sizeof(m->target));
    int edge=button && !ctx->previous_button;
    ctx->previous_button=button;
    if(edge && seat_permission && (flags&CLEAR) && a->seq==m->seq &&
       a->sent_ms==m->sent && !down && !ctx->sitting &&
       m->armed && centered(m->target) && stable_r(o) && !s[3606]){
        memset(ctx->seat,0,sizeof(ctx->seat));
        ctx->sitting=1;
        disarm(m,m->clock);
    }
    if(ctx->sitting){
        if(!seat || !transfer || !seat_permission || !(flags&CLEAR) ||
           !a->authorized || a->stop || a->owner!=m->owner ||
           m->clock-m->sent>=100 || -o[5]<.68*sqrt(o[3]*o[3]+o[4]*o[4]+o[5]*o[5]))
            return block_r(s,41);
        if(!ctx->seat[902]){
            int rc=seat(p,ctx->seat,o,u,flags|128,1);
            return rc?block_r(s,42):APPLIED;
        }
        /* Match frozen chain.c. Retain the balance history. A previous
           completed 32-frame brake window can be retired here. */
        if(s[1860]>32.)s[1860]=0.;
        if(!transfer(ctx->seat,s))return block_r(s,43);
        s[3200]=1.;
        memcpy(s+3208,o+34,14*sizeof(double));
        s[3240]=s[3480]=0.;
        ctx->sitting=0;
    }
    if(down){
        if(!a->authorized || a->stop || a->owner!=m->owner ||
           m->clock-m->sent>=100) flags&=~ENABLE_RISE;
        if(!s[3753])return rise_flow(p,s,o,u,flags,0);
        if((flags&REQUIRED)!=REQUIRED)return block_r(s,2);
        s[0]=NORMAL; s[8]=0.; s[3200]=s[3201]=1.;
        memcpy(s+3208,s+3754,14*sizeof(double));
        s[3600]=RETURN_R;
        ctx->recovered=1;
    }
    if(ctx->recovered){
        if(centered(o+48))s[3609]=s[3610]=s[3612]=0.;
        else launch_d(o,s,launch_g);
    }
    memcpy(s+3613,o+48,3*sizeof(double));
    int rc=candidate(p,s,o,u);
    if(s[0]==FALLEN){
        disarm(m,m->clock);
        if(s[3606])return block_r(s,33);
        s[3600]=DOWN_R;
    }
    return rc;
}

