/* Motion supervisor: saturations are part of the regulator, before the
   external adapter and independent joint-limit audit. Inputs in SI units. */
API int control(const double*p,double*s,const double*o,double*u){
    int i,walk=o[48]>.05;
    for(i=0;i<61;i++)if(!(fabs(o[i])<1e4))return 1;
    double x[52];
    for(i=0;i<48;i++)x[i]=o[i];
    x[5]+=1.;
    double den=bound(o[4]*o[4]+o[5]*o[5],.6,1.4);
    double rate=-(o[1]*o[4]+o[2]*o[5])/den;
    s[1]+=.13*(rate-s[1]);
    s[2]=walk?s[2]+1.:0.;
    s[3]=walk?0.:s[3]+1.;
    s[4]+=1.;
    if(walk){
        s[5]=1.;
        if(p[11]>0.)estimate(p,s,o,rate);
        else s[0]+=.02*rate;
    }else{
        s[0]+=.02*rate;
        s[6]=s[7]=s[8]=s[9]=0.;
        if(s[3]>50. && s[5])s[0]*=.95;
    }
    double correction=p[3]-p[4]*s[0]-p[5]*s[1]-p[14]*s[8]-p[15]*s[7];
    double v=o[48]*p[6]+p[7];
    double blend=(s[2]-35.)/60.;
    if(blend<0.)blend=0.;
    if(blend>1.)blend=1.;
    double side=p[8]-p[54]*s[7]-p[55]*s[8];
    side=bound(side,-.055,.055);
    x[48]=walk?v+blend*p[53]:0.;
    x[49]=walk?side:0.;
    x[50]=walk?bound(correction,-p[9],p[9]):0.;
    x[51]=1.;
    if(!walk && !s[5] && p[10]>0.){
        if(p[10]>1.5)hold(p+64,s+32,o,u);
        else quiet(p+64,s+32,o,u);
        return allocate(u);
    }
    linear(p,walk,x,u);
    if(allocate(u))return 1;
    if(walk){
        for(i=0;i<14;i++){
            double smooth=i>=5 && i<=8?p[57]:p[56];
            u[i]+=smooth*(o[34+i]-u[i]);
        }
        for(i=7;i>0;i--)s[181+i]=s[180+i];
        s[181]=u[3]+u[12];
        s[190]=(s[181]+s[182])*.63;
        s[191]=(s[187]+s[188])*.63;
    }else if(s[5] && p[18]>0. && s[3]<=15.){
        double t=s[3]-1.;
        double a=(6.-t)*.36;
        double b=(14.-t)*.15;
        if(a>1.)a=1.;if(a<0.)a=0.;
        if(b>1.)b=1.;if(b<0.)b=0.;
        b*=1.-a;
        brake(u,p+19,s[190],s[191],a);
        brake(u,p+36,s[190],s[191],b);
    }
    return allocate(u);
}
