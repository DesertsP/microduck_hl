/* Estimate how a tilt is developing during single support. Derivatives
 * use a 20 ms period. Draw down a limited gain reserve on top of a
 * continuous regulator, with fresh estimates at each support transfer. */
static void rapid_d(const double*o,double*s,double*x,const double*kn){
    double*h=s+3100;
    double forward=o[3]+.055*o[1],side=o[4]-.055*o[0];
    double risk=hypot(forward,side);
    double drive=bound((risk-kn[1])/.095,0.,1.);
    h[0]=fmax(h[0]*kn[2],drive);
    double response=.72*drive+.28*h[0];
    FootB left=foot_b(o,0),right=foot_b(o,1);
    double support=tanh((left.down-right.down)*.16);
    double tilt=hypot(o[3],o[4]);
    double growing=bound((o[3]*o[1]-o[4]*o[0])/(tilt+.025),0.,1.);
    double dir=(1.-growing)*kn[3]+growing;
    double ax=clip1(o[1]-h[1],1.2),ay=clip1(h[2]-o[0],1.2);
    h[1]+=.48*(o[1]-h[1]);h[2]+=.48*(o[0]-h[2]);
    double fx=clip1(forward,.35),fy=clip1(side,.35);
    double r=response*dir;
    x[1]+=r*(ax*kn[4]+fx*kn[5]);
    x[0]-=r*(ay*kn[6]+fy*kn[7]);
    x[3]+=r*(ax*kn[8]+fx*kn[9]);
    x[4]+=r*(ay*kn[10]+fy*kn[11]);
    double bias=bound(1.+kn[12]*support*tanh(fy*8.),.45,1.55);
    x[48]+=r*clip1(ax*kn[13]+fx*kn[14],.18);
    x[49]+=r*clip1(ay*kn[15]+fy*kn[16],.15)*bias;
    x[50]+=r*clip1(support*fx*kn[17]+fy*kn[18],.5);
    for(int i=0;i<2;i++){
        int j=i*9;double sign=i?-1.:1.;
        double stance=.5+.5*support*sign;
        double pitch=fx*r*(stance*kn[19]+(1.-stance)*kn[20]);
        double roll=fy*r*(stance*kn[21]+(1.-stance)*kn[22]);
        double flex=r*sign*(stance*kn[23]+(1.-stance)*kn[24])*fmin(risk,.45);
        x[34+j+1]+=roll;
        x[34+j+2]+=sign*pitch+.5*flex;
        x[34+j+3]+=flex;
        x[34+j+4]-=sign*pitch-.5*flex;
    }
}
