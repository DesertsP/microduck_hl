/* Explicit single-use action slots. Always apply the scale and head/leg EMA
   returned by duck_profile. The caller alone owns clear-space and mode consent.
   Reset only at a separately verified safe boundary. No automatic repetition. */
enum Slot { SITSTAND=1, CROUCH, IDLE_CHEST, GROUND_PICK, KICK_LEFT,
            KICK_RIGHT, HOP_STABLE, ROULADE, FROM_SEATED };
enum { ACTION_ARM=128, ACTION_READY=HEALTH|CLEAR|ACTION_ARM };
API int duck_profile(int slot,double *profile){
    if(!profile||slot<0||slot>FROM_SEATED)return -1;
    profile[0]=slot==CROUCH?.8:1.;
    profile[1]=slot==CROUCH?.5:1.;
    profile[2]=slot==CROUCH?.7:1.;
    return 0;
}
/* Validate package shape after the host has checked length and SHA-256.
   Gains are immutable little-endian IEEE 754 doubles. */
API int duck_check(const double*p,int n){
    if(!p || n<1600 || n>50000000)return 0;
    for(int i=0;i<n;i++){
        unsigned long long u;
        memcpy(&u,p+i,8);
        if(((u>>52)&2047ULL)==2047ULL || fabs(p[i])>1e8)return 0;
    }
    if(p[0]!=400.||p[4]!=n||p[6]!=1910001.||p[7]!=1.)return 0;
    int dir=(int)p[5];
    if(dir<1500||dir+8>=n||p[1]<550.||p[1]>=dir-148)return 0;
    static const int ticks[8]={200,175,200,140,25,25,60,50};
    int prev=dir+7;
    for(int j=0;j<8;j++){
        int at=(int)p[dir+j];
        int end=j<7?(int)p[dir+j+1]:n;
        if(at<=prev||end<at+64||end>n)return 0;
        if(p[at]!=ticks[j]||p[at+5]!=(j==1?.8:1.))return 0;
        prev=at;
    }
    return 1;
}
API int duck_action(const double*p,double*s,const double*o,double*u,int flags,int slot){
    if(s[0]==LOCKOUT)return FAULT_NO_WRITE;
    if(s[0]!=NORMAL||slot<1||slot>FROM_SEATED||s[900]<0.)return lockout(s,12);
    if(!check_input(o,flags)||(flags&ACTION_READY)!=ACTION_READY)return lockout(s,13);
    int seated=slot==FROM_SEATED;
    int id=seated?SITSTAND:slot;
    const double*q=p+(int)p[(int)p[5]+id-1];
    double r=o[3]*o[3]+o[4]*o[4]+o[5]*o[5];
    double upright=-o[5]/sqrt(r);
    if(s[900]==0.){
        if(upright<(seated?.82:.9))return lockout(s,14);
        s[900]=slot;
        s[901]=seated?100.:-50.;
    }
    if(s[900]!=slot)return lockout(s,15);
    int t=(int)s[901];
    if((t<0||id!=ROULADE)&&upright<(id==GROUND_PICK?-.08:.68))return lockout(s,16);
    if(t>=(int)q[0]+100 && upright<.96)return lockout(s,17);
    if(skill_tick(q,s+1024,t,o,u))return lockout(s,18);
    if(t<(int)q[0]+100) s[901]+=1.;
    if(s[901]>=q[0]+100.)s[902]=1.;
    return APPLIED;
}
API int duck_finished(const double*s){
    return s[0]==NORMAL && s[902]>.5;
}
