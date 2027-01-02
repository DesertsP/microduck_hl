/* S01. Development ablation: reduction of the internal speed request,
   versus symmetric reduction of fore/aft leg excursion, versus a fixed cap.
   The evaluator always receives the original command, including during braking. */
static double speed_g[12];
API void tune(const double*k){memcpy(speed_g,k,sizeof(speed_g));}

static double speed_risk(double*a,const double*o,const double*k){
    double dp=clip1(.065*(o[2]*o[4]-o[1]*o[5]),.15);
    double pr=o[3]+dp;
    double dr=clip1(.045*(o[0]*o[5]-o[2]*o[3]),.10);
    double roll=o[4]+dr;
    /* Account for tracking errors common on a loaded leg, but do not
       equate them to a material or an absolute contact force. */
    double knee=.5*((o[37]-o[9])-(o[46]-o[18]));
    double leg=fabs(o[9]+o[18]);
    double residual=bound(fabs(knee)-.025,0.,.25);
    double phase=bound(leg*1.4,0.,1.);
    a[2]+=.27*(pr-a[2]);
    a[3]+=.26*(fabs(roll)-a[3]);
    a[4]+=.20*(residual-a[4]);
    a[5]+=.19*(fabs(pr)-a[5]);
    double score=(k[6]>.5?-a[2]:a[5])+k[7]*a[4]*(1.-.45*phase)+k[8]*a[3];
    if(score>k[1])a[6]=1.;
    if(score<k[1]-k[5])a[6]=0.;
    double want=a[6]*bound((score-k[1]+k[5])/.035,0.,1.);
    a[1]+=bound(want-a[1],-k[4],k[3]);
    if(a[1]<.002)a[1]=0.;
    return a[1];
}

API int adaptive(const double*p,double*s,const double*o,double*u){
    double *a=s+3800;
    const double*k=speed_g;
    if(!check_input(o,HEALTH)||s[0]!=NORMAL)return control(p,s,o,u);
    int mode=(int)k[0];
    double amount=speed_risk(a,o,k);
    /* The input ABI promotes float32. Do not perturb already equal inputs. */
    double cap=(double)(float)k[2];
    if(mode==0)amount=o[48]>cap?1.:0.;
    if(o[48]<=.055)amount=0.;
    a[0]=amount;a[19]+=1.;
    if(amount==0.)return control(p,s,o,u);
    if(a[20]==0.)a[21]=a[19];
    a[20]+=1.;
    double v[61];memcpy(v,o,sizeof(v));
    double rate=mode==0?cap:bound(o[48]*(1.-amount*k[2]),.056,o[48]);
    if(mode!=2)v[48]=rate;
    int ret=control(p,s,v,u);
    if(ret||s[0]!=NORMAL)return ret;
    if(mode==2){
        /* The two axes of a sagittal pair have opposite sign conventions.
           Preserve the common posture while attenuating swing separation. */
        for(int i=2;i<=4;i++){
            double change=clip1(.5*(u[i]+u[i+9])*k[2]*amount,.085);
            u[i]-=change;u[i+9]-=change;
        }
    }
    for(int i=0;i<14;i++)u[i]=o[34+i]+clip1(u[i]-o[34+i],.39);
    if(allocate(u))return lockout(s,10);
    inside(s,u,1.);
    return APPLIED;
}
