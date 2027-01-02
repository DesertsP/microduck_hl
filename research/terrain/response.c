/* T01 second generation. Appended to frozen walk in the lab only.
 * Never bypass the unmodified fall detector or the actuator allocator.
 * pitch trigger, forecast time, decay, lookahead, pitch rate, hip, knee,
 * ankle gain, speed trim, hip roll, knee flex, target smoothing. */
static double terrainGains[12];
API void tune(const double*k){memcpy(terrainGains,k,sizeof(terrainGains));}
API int adaptive(const double*p,double*s,const double*o,double*u){
    const double*k=terrainGains;
    double *a=s+3800;
    if(!check_input(o,HEALTH)||s[0]!=NORMAL)return control(p,s,o,u);
    double omega=clip1(o[2]*o[4]-o[1]*o[5],3.);
    double pre=o[3]+clip1(k[1]*omega,.16);
    /* A second, causal estimate rejects isolated spikes and offsets.
       Eight most recent projections, excluding no-write frames. */
    double avg=fabs(pre);
    for(int i=7;i>=1;i--){avg+=a[21+i];a[22+i]=a[21+i];}
    a[22]=fabs(pre);
    avg*=.125;
    double hazard=bound((avg-k[0])/.024,0.,1.);
    double mismatch=fabs(o[37]-o[9])+fabs(o[46]-o[18]);
    hazard*=.84+.16*bound(4.*mismatch,0.,1.);
    a[0]+=clip1(hazard>a[0]?hazard-a[0]:-a[0]*k[2],.48);
    if(a[0]<.005)a[0]=0.;
    a[19]+=1.;
    if(a[0]==0.)return control(p,s,o,u);
    if(a[20]==0.)a[21]=a[19];
    a[20]+=1.;
    double v[61],h=a[0];
    memcpy(v,o,sizeof(v));
    /* Preserve routing, fall detection, protectors and all sensor channels. */
    if(v[48]>.075)v[48]*=1.-h*k[8];
    int ret=control(p,s,v,u);
    if(ret||s[0]!=NORMAL)return ret;
    double pitch=h*clip1(o[3]+k[3]*omega,.20);
    double roll=h*clip1(o[4]-.04*o[0],.17);
    double phase=clip1((o[9]+o[18])*.96+(o[23]+o[32])*.023,.50);
    for(int leg=0;leg<2;leg++){
        int j=leg*9;
        double side=leg?-1.:1.;
        double lift=h*k[10]*(.5+side*phase);
        /* Hip and ankle pitch axes oppose knee; flexion keeps foot level. */
        double corr[4]={roll*k[9],side*(pitch*k[5]+.5*lift),
                        side*(pitch*k[6]+lift),side*(pitch*k[7]+.5*lift+h*k[4]*omega)};
        for(int b=0;b<4;b++){
            int i=j+1+b;
            double mod=clip1(corr[b]-h*k[11]*(u[i]-o[34+i]),.075);
            double prior=a[1+i];
            double delta=prior+clip1(mod-prior,.035);
            a[1+i]=delta;
            u[i]+=delta;
        }
    }
    if(allocate(u))return lockout(s,10);
    inside(s,u,1.);
    return APPLIED;
}
