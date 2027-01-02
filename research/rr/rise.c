/* Active only during extension. Seven-update risk scores plus a negative pitch forecast.
   s[1000..1007] live in the skill host, separate from walk state. */
static int recover(const double*p,double*s,int t,const double*o,double*u){
    int j=t-100;
    if(j<24 || j>=100)return APPLIED;
    double lead=atan2(o[3],-o[5])+.08*clip1(o[1],2.);
    if(j<=30){
        s[1005]+=-o[3]-.049*o[1]-.627*(o[8]-o[17])+.602*(o[9]-o[18])
                 -.203*(o[10]-o[19])-.008*(o[22]-o[31])
                 +.044*(o[23]-o[32])-.011*(o[24]-o[33]);
        if(j==30 && s[1005]>7.*.118 && lead<0.)s[1001]=1.;
    }
    if(j>=28 && j<=34){
        s[1006]+=-o[3]-.040*o[1]-.991*(o[8]-o[17])+.916*(o[9]-o[18])
                 -.554*(o[10]-o[19])-.066*(o[22]-o[31])
                 +.078*(o[23]-o[32])-.038*(o[24]-o[33]);
        if(j==34 && s[1006]>7.*.190 && lead<0.)s[1001]=1.;
    }
    if(j>=32 && j<=38){
        s[1000]+=-o[3]-.108*o[1]-.974*(o[8]-o[17])+.968*(o[9]-o[18])
                 -.704*(o[10]-o[19])-.067*(o[22]-o[31])
                 +.038*(o[23]-o[32])-.030*(o[24]-o[33]);
        if(j==38 && s[1000]>7.*RR_LIMIT && lead<0.)s[1001]=1.;
    }
    if(!s[1001])return APPLIED;
    double weight=s[1007]++<14?1.:0.;
    const double coeff[3]={RR_HIP,RR_KNEE,RR_ANKLE};
    for(int i=0;i<3;i++){
        double *v=s+1002+i;
        *v+=clip1(weight*coeff[i]-*v,.05);
        u[2+i]+=*v;u[11+i]-=*v;
    }
    s[984]+=1.;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}

