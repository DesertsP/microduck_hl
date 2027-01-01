/* Blend the normal and rescue gains smoothly. A bounded washout keeps
   extra damping through the next contact without a fixed replay clock. */
static const double *adapt_d(const double*o,double*s,double*v){
    const double *k=knob_b;
    if(k[0]>=0.)return k;
    double *h=s+3290;
    double rx=o[3]+.05*o[1],ry=o[4]-.05*o[0];
    double risk=hypot(rx,ry);
    double drive=bound((risk+k[0])/.075,0.,1.);
    h[0]=fmax(h[0]*k[62],drive*drive*(3.-2.*drive));
    h[1]+=h[0];
    h[2]=fmax(h[2],h[0]);
    double gain=h[0]*k[63];
    for(int i=0;i<64;i++)v[i]=k[i];
    for(int i=2;i<=60;i++){
        if(i==33||i==47)continue;
        v[i]+=gain*(urgent_d[i]-v[i]);
    }
    v[33]=1.;
    return v;
}
