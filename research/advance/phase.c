/* Incremental phase, leg loading and capture corrections. Controller receives
 * joint and inertial data only. The lower foot is an estimate of contact. */
static void gait_c(double*s,const double*o,double*u,const double*k,double risk){
    double *h=s+3240;
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double load=.5+.5*tanh((l.down-r.down)*.20);
    double yl=.048+.090*o[7]-.11*o[4],yr=-.048+.090*o[16]-.11*o[4];
    if(h[0]){
        double vx=.05*((h[1]-l.reach)*load+(h[2]-r.reach)*(1.-load));
        double vy=50.*((h[3]-yl)*load+(h[4]-yr)*(1.-load));
        h[5]+=.24*(clip1(vx,.7)-h[5]);h[6]+=.24*(clip1(vy,.7)-h[6]);
    }
    h[0]=1.;h[1]=l.reach;h[2]=r.reach;h[3]=yl;h[4]=yr;
    double moving=hypot(o[48],o[49])+.08*fabs(o[50]);
    double alert=bound((risk-.073)/.105,0.,1.);
    h[7]=fmax(alert,h[7]*.91);
    double active=fmax(h[7],bound(moving*10.,0.,1.));
    double ex=clip1(h[5]-.52*o[48],.4);
    double ey=clip1(h[6]-.42*o[49],.35);
    double height=clip1(.001*fmax(l.down,r.down)-.11,.028);
    double err=clip1(ex*.19+height*1.9+o[3]*.13,.065);
    double sync=(2.*load-1.-sin(h[8]))*cos(h[8]);
    double drift=clip1(.14*sync,.09);
    h[8]+=active*(.235+drift+k[30]*err);
    if(h[8]>6.283185307179586)h[8]-=6.283185307179586;
    double cycle=sin(h[8]);
    double support=.65*load+.35*(.5+.5*tanh(2.*cycle));
    double amp=active*(.28+.72*h[7]);
    for(int i=0;i<2;i++){
        int j=9*i;double side=i?-1.:1.;
        double stance=i?1.-support:support;
        double swing=1.-stance;
        double lift=amp*(k[31]*(swing-.48*stance)*.038
                     -k[30]*side*cycle*.009);
        double dx=amp*swing*k[32]*clip1(.10*ex+.11*(o[3]+.045*o[1]),.046);
        double dy=amp*swing*k[32]*clip1(.095*ey+.10*(o[4]-.045*o[0]),.041);
        u[j+1]+=dy;
        u[j+2]-=side*(dx+.5*lift);
        u[j+3]-=side*lift;
        u[j+4]+=side*(dx-.5*lift);
    }
}

