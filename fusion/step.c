/* Momentary damping under load, and recovery steps before the torso crosses
   the fall threshold.  No injected force, episode phase or absolute clock. */
static void step_bias(double*s,const double*o,double*u,double exposure){
    double front=clip1(o[3]+F[10]*o[1],.45);
    double lateral=clip1(o[4]-F[10]*o[0],.45);
    double *b=s+3770;
    double load=.5+.5*tanh(.2*(foot_b(o,0).down-foot_b(o,1).down));
    double speed=b[0]?clip1((load-b[1])*3.,1.):0.;
    b[0]=1.;b[1]=load;
    double transition=1.-fabs(2.*load-1.);
    double hazard=bound(exposure+F[34]*transition*exposure,0.,1.);
    b[2]=fmax(hazard,b[2]*F[35]);
    for(int leg=0;leg<=1;leg++){
        int j=leg*9;
        double sign=leg?-1.:1.;
        double stance=leg?1.-load:load;
        double air=1.-stance;
        double thrust=b[2]*(F[36]*stance*front+F[37]*air*front);
        double lift=b[2]*(F[38]*air+F[39]*speed*sign);
        u[j+1]+=b[2]*F[40]*air*lateral;
        u[j+2]-=sign*(thrust+.5*lift);
        u[j+3]-=sign*lift;
        u[j+4]+=sign*(thrust-.5*lift);
    }
    if(s[1860]>=1. && s[1860]<=32.){
        double w=(33.-s[1860]++)/32.;
        double accel=clip1(o[1]-s[1866],1.);
        s[1866]=o[1];
        double v=clip1(front+.02*accel+.002*s[1865],.3);
        double h=w*(v>0.?F[41]:F[42])*v;
        for(int i=0;i<=9;i+=9){
            double a=i?-h:h;
            u[i+2]+=a;u[i+3]+=a*F[13];u[i+4]+=a*F[14];
        }
    }
}

