/* Supervisory ABI, exercised only by the offline harness. Health, permissions,
 * task identity and a monotone packet sequence come from an external supervisor.
 * A new service instance begins with zero state and a single task identity. */
enum TaskBitsR { MANUAL_R=1, AUTO_R=2, CURRENT_R=4, PATH_R=8, LOCALIZED_R=16,
    REPLANNED_R=32, STOP_R=64, CANCEL_R=128, TAKEOVER_R=256, VALID_R=512 };
enum ModeR { ORIGINAL_R, DOWN_R, READY_R, RETURN_R, STOPPED_R, BLOCKED_R };
/* r[0] mode, [1] task token, [2] type, [3] invalidated, [4] last sequence,
 * [5] valid run, [6] attempt, [7] stable hold, [8] last tick. No retry. */
static int stable_r(const double*o){
    double rate=o[0]*o[0]+o[1]*o[1]+o[2]*o[2];
    return o[5]<-.94 && o[3]*o[3]+o[4]*o[4]<.019 && rate<.25;
}
static int block_r(double*s,int why){
    s[3600]=BLOCKED_R;
    return lockout(s,why);
}
static int manage_r(const double*p,double*s,const double*obs,double*u,
                    int flags,int bits,int task,int seq,int test){
    double *r=s+3600;
    if(s[0]==LOCKOUT||r[0]==BLOCKED_R)return FAULT_NO_WRITE;
    if(!check_input(obs,flags)||flags<0||flags>127||bits<0||bits>1023||task<0||seq<0)
        return block_r(s,30);
    if(bits&TAKEOVER_R)return block_r(s,31);
    double o[61];memcpy(o,obs,sizeof(o));
    int kind=bits&3;
    if(!r[8]){r[1]=task;r[2]=kind;}
    r[8]++;
    if(!(bits&VALID_R)||task==0||kind!=r[2]||task!=r[1]||
        (kind!=MANUAL_R&&kind!=AUTO_R)||(bits&(STOP_R|CANCEL_R)))r[3]=1.;
    int newer=seq>r[4];
    if(newer)r[4]=seq;
    int packet=(bits&CURRENT_R)&&newer;
    int route=kind==MANUAL_R||((bits&(LOCALIZED_R|REPLANNED_R))==(LOCALIZED_R|REPLANNED_R));
    int moving=fabs(o[48])>.02||fabs(o[49])>.02||fabs(o[50])>.06;
    int ready=packet&&route&&(bits&PATH_R)&&!r[3]&&((flags&REQUIRED)==REQUIRED);
    if(r[0]==READY_R){
        if((flags&REQUIRED)!=REQUIRED)return block_r(s,2);
        if(!stable_r(o)){r[7]=0.;r[5]=0.;}
        else {
            r[7]++;
            r[5]=ready&&moving?r[5]+1.:0.;
        }
        if(test && r[5]>=8 && r[7]>=25){
            /* Only RECOVERED may transfer ownership. Retain the one-shot
             * record, never a velocity, a gait history or an old target. */
            if(s[0]!=RECOVERED||s[6]<50||!r[6])return block_r(s,32);
            double saved[16],step_count=s[3300],shield_count=s[3301];
            memcpy(saved,r,sizeof(saved));
            duck_reset(s);
            memcpy(r,saved,sizeof(saved));
            s[3300]=step_count;s[3301]=shield_count;
            r[0]=RETURN_R;
        }
    }
    if(r[0]==ORIGINAL_R||r[0]==RETURN_R||r[0]==STOPPED_R){
        if(r[0]==RETURN_R && (!ready||!moving))r[0]=STOPPED_R;
        if(r[0]==STOPPED_R || (r[0]==ORIGINAL_R && (r[3]||!packet||!(bits&PATH_R))))o[48]=o[49]=o[50]=0.;
        if(r[0]==RETURN_R){
            double f=bound((r[9]+1.)/(kind==AUTO_R?24.:32.),0.,1.);
            r[9]++;
            o[48]*=f*(kind==AUTO_R?.76:.90);
            o[49]*=f;
            o[50]*=f*(kind==AUTO_R?.72:1.);
        }
        int ret=test?candidate(p,s,o,u):adaptive(p,s,o,u);
        if(s[0]==LOCKOUT){r[0]=BLOCKED_R;return FAULT_NO_WRITE;}
        if(s[0]==FALLEN){
            if(r[6])return block_r(s,33);
            r[0]=DOWN_R;
        }
        return ret;
    }
    o[48]=o[49]=o[50]=0.;
    if(bits&STOP_R && s[0]!=RECOVERED)flags&=~ENABLE_RISE;
    int ret=duck_step(p,s,o,u,flags);
    if(s[2])r[6]=1.;
    if(s[0]==LOCKOUT)r[0]=BLOCKED_R;
    if(s[0]==RECOVERED && r[0]==DOWN_R){
        r[0]=READY_R;r[5]=r[7]=0.;
    }
    return ret;
}
API int task_r(const double*p,double*s,const double*o,double*u,int flags,int bits,int token,int sequence){
    return manage_r(p,s,o,u,flags,bits,token,sequence,1);
}

