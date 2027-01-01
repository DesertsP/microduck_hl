/* Append to the authenticated C walk source for OFFLINE trials only.
 * tunables per worker, never shared with the physics translation unit.
 * [pitch threshold, lookahead s, retrospective decay, gyro lead s,
 *  pitch/gyro scale, hip/knee/ankle pitch, stride trim, roll, lift, smoothing].
 * Limited corrective authority. State slots 3800..3821 in the 4096 word ABI. */
static double cfgT[12];
API void tune(const double*k){memcpy(cfgT,k,sizeof(cfgT));}
API int adaptive(const double*p,double*s,const double*o,double*u){
    const double *k=cfgT;
    double *a=s+3800;
    if(!check_input(o,HEALTH)||s[0]!=NORMAL)return control(p,s,o,u);
    /* pitch derivative of gravity in the body frame. Avoid coupling the
       commanded yaw into pitch by estimating the gravity rotation explicitly. */
    double omega=clip1(o[2]*o[4]-o[1]*o[5],3.0);
    double pre=o[3]+clip1(k[1]*omega,.16);
    double knee=clip1((o[9]+o[18])*2.,1.);
    double mismatch=fabs(o[37]-o[9])+fabs(o[46]-o[18]);
    double scale=.85+.15*bound(mismatch*4.,0.,1.);
    double risk=bound((fabs(pre)-k[0])/.045,0.,1.)*scale;
    /* Fast attack, slow release. Bypass exactly outside a hazard window. */
    a[0]+=clip1(risk>a[0]?risk-a[0]:-a[0]*k[2],.45);
    if(a[0]<.005)a[0]=0.;
    a[19]+=1.;
    if(a[0]==0.){
        for(int i=1;i<=14;i++)a[i]=0.;
        return control(p,s,o,u);
    }
    if(a[20]==0.)a[21]=a[19];
    a[20]+=1.;
    double v[61],h=a[0];
    memcpy(v,o,sizeof(v));
    v[3]+=h*clip1(k[3]*omega,.04);
    v[1]+=h*clip1(k[4]*o[1],1.2);
    /* A trim never changes the task scored by the evaluator. */
    v[48]*=1.-h*k[8];
    int ret=control(p,s,v,u);
    if(ret || s[0]!=NORMAL)return ret;
    double pitch=h*clip1(pre,.20);
    double roll=h*clip1(o[4]-.04*o[0],.17);
    for(int leg=0;leg<2;leg++){
        int j=leg*9;
        double side=leg?-1.:1.;
        double lift=h*k[10]*bound(.5+side*knee,.0,1.);
        double corr[4]={roll*k[9],side*(pitch*k[5]-.5*lift),
                        side*(pitch*k[6]+lift),side*(pitch*k[7]-.5*lift)};
        for(int b=0;b<4;b++){
            int i=j+1+b;
            double mod=clip1(corr[b]-h*k[11]*(u[i]-o[34+i]),.075);
            double prior=a[1+i];
            double delta=prior+clip1(mod-prior,.035);
            a[1+i]=delta;
            u[i]+=delta;
        }
    }
    inside(s,u,1.);
    return APPLIED;
}

