/* Reacquire a live, freshly authorized twist after standing up.
   Ramp starts over on loss of authorization. Use short start assistance
   and a bounded yaw correction, never a stored pre-fall destination. */
static void launch_d(double*o,double*s,const double*g){
    double*r=s+3600;
    double elapsed=r[9]++;
    double scale=bound((elapsed+1.)/g[0],0.,1.);
    double burst=bound(1.-elapsed/g[1],0.,1.);
    double x=o[48],y=o[49],w=o[50];
    double t=fabs(w);
    if(t<.06){
        if(x<-.045)x*=1.+burst*g[3];
        else if(x>.045)x*=1.+burst*g[2];
        if(fabs(y)>.045)y*=1.+burst*g[4];
    }else if(t<.65){
        x*=1.+burst*g[5];
        r[10]=clip1(.996*r[10]+.02*(w-o[2]),.48);
        w+=clip1(g[6]*r[10]+g[7]+g[8]*w,.68);
    }else{
        w*=1.+g[9];
    }
    o[48]=scale*clip1(x,.30);
    o[49]=scale*clip1(y,.18);
    o[50]=scale*clip1(w,1.3);
}
