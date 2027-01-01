/* Re-estimate load transfer every 20 ms from foot geometry. No force
 * labels or injected onset. Each stable exchange resets the swing clock. */
static void track_r(double*a,const double*o){
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double down=l.down-r.down;
    a[15]+=.55*(down-a[15]);
    double who=a[15]>2.5?1.:(a[15]<-2.5?-1.:0.);
    a[16]++;
    if(who && who!=a[14] && a[16]>=3.){
        if(a[14]&&a[2]>0.)a[17]++;
        a[14]=who;a[16]=0.;
    }
    a[18]=.5*(l.reach+r.reach);
    a[19]=.5*(l.reach-r.reach);
    a[20]=clip1(a[15]*.1,1.);
    a[21]+=.45*(o[1]-a[21]);
    a[22]+=.45*(o[0]-a[22]);
}
static void stride_r(double*a,const double*o,double*v,const double*k){
    double res[14],h=bound((15.-a[3])*.10,0.,1.);
    if(h>0.)residual_r(o,res);
    double px=o[3]+.055*a[21],py=o[4]-.055*a[22];
    double ax=clip1(px*3.5,1.),ay=clip1(py*4.,1.);
    double xy=sqrt(px*px+py*py);
    double touchdown=bound(9.-12.*xy,4.,9.);
    double lift=clip1((touchdown-a[16])*.36,1.);
    double sustain=a[17]<3.?1.:.35;
    for(int i=0;i<14;i++){
        int d=i<5?1:-1;
        int axis=i>=9?i-9:i;
        if(h>0.){
            double scale=(i>=5&&i<=8)?k[26]:axis>=2?k[24]:k[25];
            v[i]+=h*scale*clip1(res[i],.38);
        }
        if(i>=5&&i<=8)continue;
        double support=.5*(1.+d*a[20]),swing=1.-support;
        double reach=a[18]+d*a[19];
        /* Anticipate the required foot position relative to the trunk.
         * Steering the hip and ankle in opposite directions keeps the sole flat. */
        double err=clip1((6.+42.*ax-reach)*.018,1.);
        double forward=k[27]*err*swing*sustain;
        double cross=k[28]*ay*swing*sustain;
        double flex=k[29]*(swing*lift-.35*support)*sustain;
        double pitch=k[30]*clip1(.6*a[21]+ax,1.)*support;
        double roll=k[31]*clip1(-.6*a[22]+ay,1.)*support;
        if(axis==1)v[i]+=cross+roll;
        if(axis==2)v[i]+=d*(.5*flex-forward-.4*pitch);
        if(axis==3)v[i]+=d*flex;
        if(axis==4)v[i]+=d*(.5*flex+forward+pitch);
    }
}

