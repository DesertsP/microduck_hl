/* F: finite-history linear predictions of signed backward pitch at three
   horizons. No load sensors or ground state. Input x holds public channels
   0..50, the base controller's 14 actions and a constant 1. */
static void look_features(double*h,const double*x,double*f){
    for(int j=0;j<65;j++){
        double v=x[j]+(j==5?1.:0.);
        double next=h[j]+.30*(v-h[j]);
        double old=h[65+j]+.14*(next-h[65+j]);
        f[j]=v;
        f[j+65]=h[j];
        f[j+130]=h[65+j];
        h[j]=next;
        h[65+j]=old;
    }
    double phase=x[9]+x[18]+.03*(x[23]+x[32]);
    double lateral=x[4]-.05*x[0];
    double pred=x[3]+.055*(x[2]*x[4]-x[1]*x[5]);
    double vars[]={
        x[3],pred,x[1],x[4],lateral,x[0],x[2],
        x[8]-x[17],x[9]-x[18],x[10]-x[19],
        x[22]-x[31],x[23]-x[32],x[24]-x[33],
        x[53]-x[62],x[54]-x[63],x[55]-x[64],
        x[36]-x[45],x[37]-x[46],x[38]-x[47],
        x[9]+x[18],x[54]+x[63],phase,
        x[22]+x[31],x[23]+x[32],
        x[37]+x[46],x[48],x[49],x[50]
    };
    double *tail=f+195;
    for(int j=0;j<28;j++){
        double v=vars[j];
        *tail++=v*fabs(v);
        *tail++=v*phase;
        *tail++=v*fabs(phase);
        *tail++=v*pred;
        *tail++=v*lateral;
        *tail++=v*(x[48]>.05);
        *tail++=v*fabs(x[50]);
    }
    *tail=1.;
}
