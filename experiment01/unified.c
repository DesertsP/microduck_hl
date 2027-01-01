/* Portable 50 Hz controller. The caller owns a zeroed 4096-double state,
   immutable validated constants, 61 sensor/command values and 14 raw targets.
   Only a zero status authorizes target use. Always check the caller interlocks.
   State 0..159 is reserved for safety, 160..479 gait, 500..579 direction. */
API int duck_step(const double*p,double*s,const double*o,double*u,int flags){
    int result=detect(s,o,flags);
    if(result)return result;
    if(s[0]!=NORMAL){
        result=get_up(p+8,s,o,u);
        if(result)return result;
    }else{
        int steering=fabs(o[49])>.02||fabs(o[50])>.06||o[48]<-.02;
        int rest=fabs(o[48])<=.02&&!steering;
        if(steering && !s[590]){
            s[590]=1.;
            if(s[592]>0.){
                for(int j=0;j<3;j++)s[523+j]=s[594+j];
                s[520]=1.;
            }
        }
        s[591]=rest?s[591]+1.:0.;
        s[592]=rest?0.:s[592]+1.;
        for(int j=0;j<3;j++)s[594+j]=o[48+j];
        if(s[590]){
            result=steer(p+(int)p[1],s+500,o,u);
            if(s[591]>=100. && p[2]>.5){
                /* Re-enter straight idle without discarding the actual last command. */
                for(int i=160;i<580;i++)s[i]=0.;
                s[165]=1.;
                s[163]=100.;
                s[461]=1.;
                s[590]=0.;
            }
        }else result=straight(p+(int)p[0],s+160,o,u);
        if(result)return lockout(s,10);
    }
    for(int i=0;i<14;i++)if(!valid_number(u[i]))return lockout(s,11);
    return APPLIED;
}
/* The basic simulator ABI assumes valid synchronous frames. Without an
   independent clearance signal the get-up interlock stays closed. */
API int control(const double*p,double*s,const double*o,double*u){
    return duck_step(p,s,o,u,HEALTH);
}
API void duck_reset(double*s){
    for(int i=0;i<4096;i++)s[i]=0.;
}
