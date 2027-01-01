/* Reverse start experiments. Included just before omnistep.
   Compile-time constants per candidate. No scene information. */
static double rev_mix(double x){
    double t=bound(x,0.,1.);
    return t*t*(3.-2.*t);
}
static double rev_comp(double vx){
    /* Lateral and yaw terms have a shared onset. */
    return rev_mix((-vx-.02)/.04);
}
static double rev_speed(double vx,double ay,double boost){
    double x=-vx;
    if(x<=.02 || x>=.145 || ay>=.055)return vx;
    double bias=boost*(1.-x/.145);
    return vx-bias*rev_mix((x-.02)/REV_WIDTH)*rev_mix((.055-ay)/.03);
}
static void rev_start(double *vx,double *vy,double elapsed,double phase,
                      double *seen,double pitch,double delta,double ax){
    /* A measured knee difference is only a transfer proxy.
       Its sign is unreliable before first lift. No signed lateral jab. */
    if(*vx>=-.02 || elapsed>42.)return;
    if(phase>.20)*seen=1.;
    double predicted=pitch+clip1(.045*delta,.09);
    double weak=(*seen==0.)*rev_mix((elapsed-12.)/5.)*rev_mix((31.-elapsed)/6.);
    double sway=rev_mix((-predicted-.030)/.065);
    double local=rev_mix((.115-ax)/.035);
    double gain=(weak*.26+sway*.38)*REV_SENSE*rev_mix((42.-elapsed)/7.)*local;
    if(gain>0.){
        double target=*vx*(1.-gain);
        *vx=target<-.021?target:(*vx<-.021?-.021:*vx);
        *vy*=1.-.35*gain;
    }
    /* The stock slew limiter only operates when was is true. */
    if(REV_RAMP>0.){
        double bound1=REV_RAMP*elapsed;
        if(*vx < -bound1)*vx+=(-bound1-*vx)*local;
    }
}
