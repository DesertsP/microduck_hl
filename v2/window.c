/* F04. Distinguish rising instability from a late, high-speed pitch event.
   A new corrective manoeuvre must begin while moving; one already in
   progress may continue through settling. Insufficient confidence keeps the
   original command unchanged, and we reassess after the next stable phase. */
static int update(double*a,const double*o,double pred){
    const double*k=g_bridge;
    double v=o[3]+clip1(.055*(o[2]*o[4]-o[1]*o[5]),.15);
    a[25]+=.30*(v-a[25]);
    a[26]+=(pred-a[26])*.65;
    double risk=(1.-k[3])*a[26]-k[3]*a[25];
    int recent=eligible(a,o);
    if(risk<k[0]-.03)a[35]=0.;
    int unstable=risk>=k[0] && o[3]<-k[1];
    int first=a[22]<=0.;
    int ready=recent && o[48]>.055 && !a[35];
    double radius2=o[3]*o[3]+o[4]*o[4];
    int timely=radius2<k[5]*k[5] && fabs(o[1])<k[9]
               && a[30]-a[29]>=k[10] && (a[31]-.35*a[29])>=k[11];
    int trigger=unstable && recent && (!first || (ready && timely));
    if(first && unstable && !trigger)a[35]=1.;
    if(trigger)a[22]=k[6]+k[7];
    if(!recent && a[22]>k[7])a[22]=k[7];
    double target=trigger?1.:(a[22]>k[7]?.5:0.);
    a[23]+=bound(target-a[23],-.035,.20);
    a[0]=a[22]<=0.?0.:bound(a[22]/(k[7]+.00001),0.,1.);
    if(a[22]>0.)a[22]-=1.;
    return a[0]>0.;
}

API int adaptive(const double*p,double*s,const double*o,double*u){
    double *a=s+3800;
    const double*k=g_bridge;
    int ret=control(p,s,o,u);
    if(ret||s[0]!=NORMAL)return ret;
    a[19]+=1.;
    if(!update(a,o,prediction(a,o,u)))return APPLIED;
    if(a[20]==0.)a[21]=a[19];
    a[20]+=1.;
    double v[61],b[14];
    memcpy(v,o,sizeof(v));
    if(o[48]>.055)v[48]=bound(o[48]*(1.-a[23]*k[2]),.055,o[48]);
    stance_b(v,b);
    for(int i=0;i<14;i++){
        double delta=k[4]*clip1(b[i]-u[i],k[8]);
        double z=u[i]+a[0]*delta;
        u[i]=o[34+i]+clip1(z-o[34+i],.39);
    }
    if(allocate(u))return lockout(s,10);
    inside(s,u,1.);
    return APPLIED;
}
