/* A fall can settle with upright torso and deeply flexed legs. With
   clearance, let the same single attempt unload the tucked pose smoothly.
   If supine or lateral, continue the registered roll/get-up sequence. */
static int uncoil_d(double*s,const double*o,double*u,int flags){
    double *a=s+3650;
    double up=-o[5]/sqrt(o[3]*o[3]+o[4]*o[4]+o[5]*o[5]);
    double rate=o[0]*o[0]+o[1]*o[1]+o[2]*o[2];
    if(!a[1]){
        if(s[0]!=FALLEN || s[2] || up<=.59 || rate>.49 || (flags&REQUIRED)!=REQUIRED){
            a[0]=0.;
            return -1;
        }
        if(++a[0]<12.)return -1;
        a[1]=1.;s[0]=NEUTRAL;s[1]=0.;s[2]=1.;
        for(int i=0;i<14;i++)a[8+i]=o[34+i];
    }
    if((flags&REQUIRED)!=REQUIRED)return lockout(s,2);
    if(a[1]==2.){for(int i=0;i<14;i++)u[i]=0.;return APPLIED;}
    double t=++a[2];
    s[3]++;
    double frac=bound(t/UNCOIL_FRAMES,0.,1.);
    double alpha=frac*frac*(3.-2.*frac);
    for(int i=0;i<14;i++){
        u[i]=a[8+i]*(1.-alpha);
        s[16+i]=u[i];
    }
    if(t>=UNCOIL_FRAMES && stable_r(o))a[3]++;
    else a[3]=0.;
    if(a[3]>=50.){
        a[1]=2.;s[6]=a[3];s[0]=RECOVERED;
    }else if(t>=UNCOIL_FRAMES+20 && (up<=.59 || t>=UNCOIL_FRAMES+115)){
        a[1]=0.;s[1]=0.; /* Neutral roll selection, same attempt. */
    }
    return APPLIED;
}
