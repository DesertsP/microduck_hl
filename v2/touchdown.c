/* Predict horizontal swing-foot travel over the next two nominal frames.
   Only the commanded and measured joint angles, rates and body gravity
   enter this estimate. Units in foot_b are millimetres. */
static void soften_swing_v2(double*a,const double*o,double*u,double gain,double lead){
    if(gain==0.)return;
    double v[51];
    memcpy(v,o,sizeof(v));
    for(int j=0;j<14;j++){
        /* Use a limited increment. The true lag on each joint is unknown. */
        double rate=clip1(o[20+j]*.02,.24);
        double residual=clip1(o[34+j]-o[6+j],.45);
        v[6+j]+=clip1(.74*rate+lead*residual,.33);
    }
    v[3]+=clip1(.026*(o[2]*o[4]-o[1]*o[5]),.08);
    v[4]+=clip1(.026*(o[0]*o[5]-o[2]*o[3]),.08);
    FootB now[2]={foot_b(o,0),foot_b(o,1)};
    FootB next[2]={foot_b(v,0),foot_b(v,1)};
    for(int i=0;i<2;i++){
        int leg=(i?9:0),mirror=(i?-1:1);
        double gap=now[1-i].down-now[i].down;
        double end=next[1-i].down-next[i].down;
        double swing=bound((gap+3.)*.125,0.,1.);
        double approach=bound((gap-end+1.)*.25,0.,1.);
        double weight=swing*approach*bound((21.-end)/11.,0.,1.);
        /* Relative to the opposite foot rather than unobservable base speed. */
        double shift=(next[i].reach-now[i].reach)-(next[1-i].reach-now[1-i].reach);
        double step=shift-clip1(shift,9.);
        double target=gain*weight*clip1(step/95.,.12);
        a[267+i]+=.62*(target-a[267+i]);
        double d=mirror*clip1(a[267+i],.05)*a[0];
        u[leg+2]+=d;
        u[leg+3]-=.30*d;
        u[leg+4]-=.65*d;
    }
}
