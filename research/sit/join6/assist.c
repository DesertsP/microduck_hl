static const double front6[][6]={{0, 0, 0, 0, 0, 0}, {0.017, 0.159, 0.04, 0.152, 10, 1}, {-0.056, 0.251, 0.142, 0.101, 3, 1}, {0.018, 0.133, 0.149, 0.151, 10, 1}, {0.142, -0.145, 0.073, -0.089, 10, 1}, {0.19, -0.026, 0.146, -0.063, 5, 1}, {-0.044, -0.151, 0.029, -0.054, 10, 1}, {0.266, 0.072, 0.002, -0.124, 7, 1}};
static const double rear6[][6]={{0, 0, 0, 0, 0, 0}, {14, 0.509, -0.138, 0.536, 0.035, 1}, {14, 0.535, 0.591, 0.621, -0.226, 1}, {14, 0.951, -0.146, -0.228, 0.078, 1}, {14, 0.588, 0.349, -0.206, 0.076, 1}};
static const double posterior_gains[4]={.05,-.07,-.19,0};
/* Preserve the early transfer. Add a separate phase after knee extension. */
static int baseline(const double*p,double*s,int t,const double*o,double*u){
    int j=t-100;
    if(!gains[5] || j<14 || j>=165)return APPLIED;
    double pitch=atan2(o[3],-o[5]),rate=clip1(o[1],2.);
    if(!s[985] && j<=18 && pitch+.04*rate<-.03)s[985]=j+1;
    if(s[985] && j<=49){
        int age=j+1-(int)s[985];
        if(pitch+.065*rate>.048 || age>=6)s[986]=1.;
        const double q0[3]={.12,-.12,-.08};
        for(int i=0;i<3;i++){
            double*v=s+970+i;
            *v+=clip1((s[986]?0.:q0[i])-*v,.065);
            u[2+i]+=*v;u[11+i]-=*v;
        }
        s[984]++;
    }
    if(j>=27 && 1){
        double pred=pitch+.080*rate;
        if(!s[960] && j<115){
            if(1 && j<64 && pitch<-.024 && pred<-.04)s[960]=1;
            if(0 && j>=40 && pitch>.066 && pred>.085)s[960]=-1;
        }
        if(s[960]){
            double dir=s[960];
            double scale=bound((.012-dir*pred)/.065,0.,1.);
            if(dir*(pred-.018)>.025 || s[961]>=9.)s[962]=1.;
            for(int i=0;i<4;i++){
                double*v=s+963+i;
                *v+=clip1((s[962]?0.:dir*posterior_gains[i]*scale)-*v,.06);
                if(i==3)u[5]+=*v;
                else {u[2+i]+=*v;u[11+i]-=*v;}
            }
            s[961]++;s[984]++;
        }
    }
    if(!s[984])return APPLIED;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
/* [preload, posterior gain, entry, risk, lead, enabled] */
static int prior(const double*p,double*s,int t,const double*o,double*u){
    if(!0.055)return APPLIED;
    int status=baseline(p,s,t,o,u),j=t-100;
    if(j==0)s[951]=o[3];
    if(status||j<3||j>155)return status;
    double pitch=atan2(o[3],-o[5]),rate=clip1(o[1],2.);
    int changed=0;
    if(0.85 && j<=20 && s[951]>=0.1){
        double scale=j<13?bound((s[951]-0.1+.005)*32.,0.,1.)*0.85:0.;
        const double d[3]={.10,-.10,-.08};
        for(int i=0;i<3;i++){
            double*v=s+953+i;
            *v+=clip1(scale*d[i]-*v,.07);
            u[2+i]+=*v;u[11+i]-=*v;
        }
        changed=1;
    }
    if(j>=19 && 1.2){
        double risk=-pitch-0.05*clip1(rate,1.8)-0.04;
        // Past peak measured lean is a stronger gate than a single noisy gyro sample.
        if(pitch < -0.055 && j<=38)s[959]=1.;
        if(!s[959])risk=0.;
        double err=j>=114?0.:bound(risk*12.,0.,1.)*1.2;
        if(err>0)s[952]=1.;
        if(s[952]){
            const double d[4]={.16,-.12,-.10,.28};
            for(int i=0;i<4;i++){
                double*v=s+979-i;
                *v+=clip1(err*d[i]-*v,.07);
                if(i==3)u[5]+=*v;else {u[2+i]+=*v;u[11+i]-=*v;}
            }
            changed=1;
        }
    }
    if(!changed)return APPLIED;
    s[984]++;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
/* Target a quiet support after extension. Effects taper as projection returns. */
static int v4(const double*p,double*s,int t,const double*o,double*u){
    if(!2.0)return APPLIED;
    int status=2.0<0?baseline(p,s,t,o,u):prior(p,s,t,o,u);
    int j=t-100;
    if(status||j<14||j>135||2.0<2)return status;
    const double l[14]={-7.18,0,39.35,-25.18,8.61,-28.07,11.77,0,0,7.18,0,-39.35,25.18,-8.61};
    double x=132.06*o[3]-6.41;
    for(int i=0;i<14;i++)x+=l[i]*o[6+i];
    if(j==14)s[941]=x;
    double speed=clip1(x-s[941],5.);
    s[941]=x;
    double look=x+speed*0.0;
    double err=0.;
    if(j>=15 && look>8.0)err=-0.0*bound((look-8.0)/9.,0.,1.);
    if(j>=21 && look< -13.0)err=1.3*bound((-look-13.0)/9.,0.,1.);
    if(j>105)err=0.;
    if(err!=0.)s[942]=1.;
    if(!s[942])return APPLIED;
    const double d[4]={.22,-.16,-.12,.28};
    for(int i=0;i<4;i++){
        double*v=s+943+i;
        *v+=clip1(err*d[i]-*v,.075);
        if(i==3)u[5]+=*v;else {u[2+i]+=*v;u[11+i]-=*v;}
    }
    s[984]++;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
/* Use projected excess only after the forward weight transfer. */
static int v5(const double*p,double*s,int t,const double*o,double*u){
    if(!10.0)return APPLIED;
    int j=t-100;
    int rc=v4(p,s,t,o,u);
    if(rc||j<15||j>191||10.0<0)return rc;
    const double l[14]={-7.18,0,39.35,-25.18,8.61,-28.07,11.77,0,0,7.18,0,-39.35,25.18,-8.61};
    double x=132.06*o[3]-6.41;
    for(int i=0;i<14;i++)x+=l[i]*o[6+i];
    if(j==15)s[930]=x;
    double speed=clip1(x-s[930],4.);
    s[930]=x;
    double risk=x+speed*1.5-10.0;
    if(risk>0. && j<150)s[931]=1.;
    
    if(j>=22 && j<=40 && x< -16.0 && !s[936])s[936]=j+1;
    if(!s[931]&&!s[936])return APPLIED;
    if(s[936] && (j+1-s[936]>=6.0||x> -7.))s[937]=1;
    const double back[4]={.132,-.074,-.266,-.103},front[4]={-.04,0,.23,-.18};
    double b=s[936]&&!s[937]?0.7:0.;
    
    double amp=j>165?0.:bound(risk/9.,0.,1.);
    for(int i=0;i<4;i++){
        double*v=s+932+i;
        *v+=clip1(amp*front[i]*1.0+b*back[i]-*v,.10);
        if(i==3)u[5]+=*v;else {u[2+i]+=*v;u[11+i]-=*v;}
    }
    s[984]++;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
static const double pulse[2][16][4]={{{-0.06635, 0.10994, 0.02639, -0.03556}, {-0.11775, 0.13829, 0.11086, -0.10108}, {-0.16981, 0.15256, 0.22776, -0.08589}, {-0.19671, 0.14018, 0.29218, -0.12581}, {-0.14694, 0.07052, 0.27175, -0.18937}, {-0.09572, 0.01937, 0.21371, -0.19393}, {-0.06382, 0.0154, 0.21425, -0.17018}, {-0.01816, 0.01309, 0.19558, -0.10605}, {0.02387, 0.00341, 0.15596, -0.03797}, {0.02276, 0.00674, 0.11542, -0.00431}, {0.01518, 0.00767, 0.06728, 0.02611}, {0.01104, 0.00471, 0.0511, 0.03398}, {0.00594, 0.001, 0.01474, 0.03892}, {0.00204, 0.00046, -0.00386, 0.03835}, {0.00171, 0.00728, -0.02075, 0.03607}, {-0.0035, 0.01322, -0.01964, 0.02946}}, {{-0.04328, 0.07856, 0.04112, -0.04488}, {-0.10821, 0.16825, 0.09068, -0.126}, {-0.18841, 0.1858, 0.25882, -0.12701}, {-0.2117, 0.13333, 0.34202, -0.16081}, {-0.17154, 0.05555, 0.3515, -0.19076}, {-0.15415, 0.03635, 0.35249, -0.26007}, {-0.13507, 0.03179, 0.3232, -0.26739}, {-0.07683, 0.02678, 0.30049, -0.17422}, {-0.00709, 0.00937, 0.29889, -0.10314}, {0.00701, 0.0112, 0.22984, -0.01638}, {0.01338, 0.01072, 0.18556, 0.00344}, {0.02152, 0.01032, 0.10711, 0.01515}, {0.01898, 0.00508, 0.0378, 0.02674}, {0.00932, 0.00733, 0.00417, 0.02938}, {0.00428, 0.0046, -0.00831, 0.03377}, {0.00122, 0.01175, -0.02559, 0.02275}}};
/* Local filtered feedback around the development teacher, no model at runtime. */
static int assist(const double*p,double*s,int t,const double*o,double*u){
    if(!gains[5])return APPLIED;
    int j=t-100,rc=v5(p,s,t,o,u);
    if(rc||gains[5]<0||j<18||j>=90)return rc;

    const double *f=front6[(int)gains[0]],*b6=rear6[(int)gains[1]];
    if(j==18 && gains[0] && o[3]>gains[2])s[926]=1;
    if(j==20 && gains[1] && !s[926]){
        const double l[14]={-7.18,0,39.35,-25.18,8.61,-28.07,11.77,0,0,7.18,0,-39.35,25.18,-8.61};
        double x=132.06*o[3]-6.41;
        for(int i=0;i<14;i++)x+=l[i]*o[6+i];

        if(x< -gains[3])s[920]=o[1]<-.8?2:1;
    }
    if((!s[920]&&!s[926])||j>=43)return rc;
    for(int i=0;i<4;i++){
        double*v=s+921+i;
        double a=s[926]?(j<18+f[4]?f[i]*gains[4]:0.):j<36?pulse[(int)s[920]-1][j-20][i]*b6[i+1]:0.;
        *v+=clip1(a-*v,.105);
        if(i==3)u[5]+=*v;else {u[2+i]+=*v;u[11+i]-=*v;}
    }
    s[984]++;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
