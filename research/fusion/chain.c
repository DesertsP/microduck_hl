/* Offline supervisor exercising continuous physics across the two slot ABIs.
   The simulated sequence number is used only by the test scheduler. */
typedef int (*Seat)(const double*,double*,const double*,double*,int,int);
typedef int (*Motion)(const double*,double*,const double*,double*,int,int,int,int);
typedef int (*Carry)(const double*,double*);
static Seat sit;
static Motion motion;
static Carry send;
static double seat_state[4096];
static int stage,rest,done,interrupted,reason;
API void bind_chain(Seat a,Motion b,Carry c,int dwell){
    sit=a;motion=b;send=c;stage=done=interrupted=reason=0;rest=dwell;
    memset(seat_state,0,sizeof(seat_state));
}
API int report_chain(int item){return item==0?done:item==1?interrupted:reason;}
API int sequence(const double*p,double*s,const double*obs,double*u){
    int flags=(int)obs[51],bits=(int)obs[52],task=(int)obs[53],id=(int)obs[54];
    double o[61];memcpy(o,obs,sizeof(o));
    for(int j=51;j<=54;j++)o[j]=0.;
    if(stage==3)return 1;
    if(id==231 && s[0]==0. && s[3600]==0.)stage=1;
    if(stage==1){
        double up=-o[5]/sqrt(o[3]*o[3]+o[4]*o[4]+o[5]*o[5]);
        if(up<.68){interrupted=id;stage=2;}
        else if(seat_state[902]>.5){
            done=id;stage=2;
            send(seat_state,s);
            /* Same observer output, invalidate stale intent integrators. */
            s[3200]=1.;memcpy(s+3208,o+34,14*sizeof(double));
            s[3240]=0.;s[3480]=0.;
        }else{
            if(seat_state[901]==100. && rest>0){
                rest--;
                for(int i=0;i<14;i++)u[i]=o[34+i];
                return 0;
            }
            /* Explicit simulated posture slot approval, separate from get-up. */
            int rc=sit(p,seat_state,o,u,31|64|128,1);
            if(rc){stage=3;reason=(int)seat_state[9];}
            return rc;
        }
    }
    return motion(p,s,o,u,flags,bits,task,id);
}
