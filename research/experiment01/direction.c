/* Keep gait active during deceleration, blend the last few swing phases
   toward double stance. Slow sign reversals are computed in the body frame
   before reflection, never by blending left and right joint coordinates. */
API int control(const double*p,double*s,const double*o,double*u){
    int i;
    for(i=0;i<61;i++)if(!(fabs(o[i])<1e4))return 1;
    double w[61];
    for(i=0;i<61;i++)w[i]=o[i];
    int go=fabs(o[48])>.02||fabs(o[49])>.02||fabs(o[50])>.06;
    int was=s[20]>.5;
    s[20]=go?1.:0.;
    if(!go&&was){
        s[21]=s[23]<-.02?p[19]:p[20];
        s[22]=s[21];
    }
    if(go){
        s[21]=0.;
        for(i=0;i<3;i++){
            double x=o[48+i];
            if(was && p[21]>0.){
                double limit=(i==2?6.:1.)*p[21];
                double inc=clip1(x-s[23+i],limit);
                x=s[23+i]+inc;
            }
            s[23+i]=w[48+i]=x;
        }
        if(fabs(w[48])<.02&&fabs(w[49])<.02)w[48]+=p[22];
        if(fabs(w[48])<.02&&fabs(w[49])>.02&&s[2]<p[23])w[48]+=p[24];
    }else if(s[21]>0.){
        double f=s[21]/(s[22]+1.);
        if(p[25]>0.)f=f*p[25];
        for(i=0;i<3;i++)w[48+i]=s[23+i]*f;
        s[21]-=1.;
    }
    return reflected(p,s,w,u);
}
