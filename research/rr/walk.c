/* One decision per continuous low-speed reverse command. Observe 2.2 s
   after a 0.2 s warm-up. No contact flags, scene or position inputs. */
static double rr_estimate(const double *w,const double *m){
    double r=w[0];
    for(int i=0;i<15;i++){
        double mean=m[4+i]/110.;
        double var=m[19+i]/110.-mean*mean;
        r+=w[1+i]*mean+w[16+i]*sqrt(var>0.?var:0.);
    }
    return r;
}
API void tune(const double*k){(void)k;}
API int adaptive(const double*p,double*s,const double*o,double*u){
    double *m=s+3830;
    m[0]++;
    if(!(o[48]<-.0200001 && o[48]>-.035 && fabs(o[49])<.01 && fabs(o[50])<.04)){
        if(m[1])memset(m+1,0,33*sizeof(double));
        return control(p,s,o,u);
    }
    m[1]++;
    if(m[1]>10. && m[1]<=120.){
        for(int i=0;i<15;i++){
            double x=o[signals[i]];
            m[4+i]+=x;m[19+i]+=x*x;
        }
        if(m[1]==120.){
            double f=rr_estimate(firmness,m);
            if(f>.88 && rr_estimate(hard_v,m)>RR_MIN)m[2]=RR_SPEED;
        }
    }
    if(m[1]<130. || !m[2] || m[1]>=220.)return control(p,s,o,u);
    double z[61];memcpy(z,o,sizeof(z));
    double w=bound((m[1]-129.)/12.,0.,1.)*bound((220.-m[1])/15.,0.,1.);
    z[48]+=w*(m[2]-o[48]);
    if(!s[3820])s[3821]=m[0];
    s[3820]++;
    return control(p,s,z,u);
}

