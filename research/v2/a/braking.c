/* Two causal admission tests for pitch loss after a forward stop.
 * k[0:2] risk cutoffs, [2] reversal tilt cap, [3] available correction,
 * [4] reversal rate cap, [5] roll cap, [6:8] crest rate window,
 * [8] measured peak floor, [9] interpolation exponent, [10] yaw limit,
 * [11] crest tilt cap. All times use observed controller samples.
 */
static double cfgA[12];
API void tune(const double*k){memcpy(cfgA,k,sizeof(cfgA));}
API int adaptive(const double*p,double*s,const double*o,double*u){
    double*a=s+3800,*k=cfgA;
    int ret=control(p,s,o,u);
    if(ret || s[0]!=NORMAL){
        for(int i=0;i<296;i++)if(i!=19 && i!=20 && i!=21)a[i]=0.;
        return ret;
    }
    double body[200],tr[10];
    observeA(a,o,body);
    trendA(a,o,tr);
    double omega=tr[5],clock=tr[2],roll=fabs(o[4]);
    int braking=tr[1]>0.;
    if(!braking){
        a[28]=a[246]=a[247]=a[250]=0.;
    }else{
        if(clock<=21. && tr[6]<.18 && fabs(o[3])<.168 && roll<.154)
            a[250]=fmax(a[250],o[3]);
        /* Refusing the initial cue prevents a delayed change of controller
           during the very same swing. A fresh stop re-arms both tests. */
        int accepted=0;
        if(clock<=68. && tr[7]<=k[10] && fabs(o[2])<=2. && a[28]<=0.){
            if(!a[246] && clock>=3. && tr[6]<.135 && roll<.10 &&
               omega<-.30 && o[3]+.15*omega<-.055 && o[3]>-.104 &&
               forecastA(body,reverseA)>k[0]){
                a[246]=1.;
                if(tr[6]<=k[2] && -omega<=k[4] && roll<=k[5])accepted=1;
            }
            if(!a[247] && clock<=50. && tr[6]<.145 && roll<.085 &&
               a[250]>k[8] && omega<-.24 && o[3]>-.036 &&
               forecastA(body,crestA)>k[1]){
                a[247]=1.;
                if(tr[6]<=k[11] && -omega>=k[6] && -omega<=k[7] && roll<=k[5])
                    accepted=1;
            }
        }
        if(accepted)a[28]=1.;
        if(clock>55. && fabs(o[3])<.04 && roll<.06 && fabs(omega)<.5)a[28]=0.;
    }
    if(a[28]>0.)a[0]=1.;
    else a[0]*=.82;
    if(a[0]<.005){
        a[0]=0.;
        for(int i=1;i<=14;i++)a[i]=0.;
        return APPLIED;
    }
    if(a[20]==0.)a[21]=a[19];
    a[20]+=1.;
    const double*desired=o;
    /* LOOKUP */
        double change=a[0]*clip1(proposal-u[i],k[3]);
        a[1+i]+=clip1(change-a[1+i],k[3]);
        u[i]=o[34+i]+clip1(u[i]+a[1+i]-o[34+i],.39);
    }
    if(allocate(u))return lockout(s,10);
    inside(s,u,1.);
    return APPLIED;
}

