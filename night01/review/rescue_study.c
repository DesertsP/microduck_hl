/* Piecewise affine gain scheduling in sensor coordinates. Nearest-region
   lookup over paired phase indicators, followed by a fixed linear regulator.
   Prepack the centers contiguously to keep the search in cache. */
#include <math.h>
#define N 52
#define CFG 96
#define ROW (N*15)
#if defined(_WIN32) || defined(__TINYC__)
#define API __declspec(dllexport)
#else
#define API
#endif
#define bound(x,a,b) ((x)<(a)?(a):((x)>(b)?(b):(x)))
static int nearest(const double*centers,int count,const double*scale,const double*x){
    double z[52],best=1e50;
    int i,j,ix=0;
    for(j=0;j<52;j++)z[j]=x[j]*scale[j];
    for(i=0;i<count;i++){
        const double *p=centers+52*i;
        double q=0,h;
#define ACC(a) h=z[a]-p[a];q+=h*h;
        ACC(37) ACC(46) ACC(36) ACC(45) ACC(3) ACC(4)
        if(q>=best)continue;
        ACC(35) ACC(44) ACC(38) ACC(47) ACC(9) ACC(18)
        if(q>=best)continue;
        ACC(0) ACC(1) ACC(2) ACC(5) ACC(6) ACC(7) ACC(8)
        ACC(10) ACC(11) ACC(12) ACC(13) ACC(14) ACC(15) ACC(16) ACC(17) ACC(19)
        if(q>=best)continue;
        ACC(20) ACC(21) ACC(22) ACC(23) ACC(24) ACC(25) ACC(26) ACC(27)
        ACC(28) ACC(29) ACC(30) ACC(31) ACC(32) ACC(33) ACC(34)
        ACC(39) ACC(40) ACC(41) ACC(42) ACC(43)
        ACC(48) ACC(49) ACC(50) ACC(51)
#undef ACC
        if(q<best){ix=i;best=q;}
    }
    return ix;
}
static void linear(const double* p,int walk,const double* x,double* raw){
    const double *scale=p+CFG;
    const double *table=scale+52;
    int i,n=(int)p[0];
    if(!walk){table+=ROW*n;n=(int)p[1];}
    int j=nearest(table,n,scale,x);
    const double*g=table+52*n+j*(52*14);
    for(i=0;i<14;i++)raw[i]=0.;
    for(i=0;i<52;i++){
        double v=x[i];
        for(j=0;j<14;j++)raw[j]+=v*(*g++);
    }
}
static int allocate(double*raw){
    static const double low[14]={-.43,-.295,-.85,-.85,-.85,-.85,-.85,-.85,-.34,-.51,-.47,-.85,-.85,-.76};
    static const double high[14]={.51,.47,.85,.85,.76,.69,.85,.85,.34,.43,.295,.85,.85,.85};
    for(int i=0;i<14;i++){
        if(!(fabs(raw[i])<10.))return 1;
        raw[i]=bound(raw[i],low[i],high[i]);
    }
    return 0;
}

/* Stationary leg trim with filtered inertial feedback and noise bands.
   Developed independently of the walking reference. */
#include <math.h>
#define clip1(x,a) ((x)>(a)?(a):((x)< -(a)? -(a):(x)))
#define dead(x,a) ((x)>(a)?(x)-(a):((x)< -(a)?(x)+(a):0.))
static void quiet(const double *p,double *s,const double *o,double *u){
    int j;
    double alpha=p[12];
    double sensors[4]={o[3],-o[4],o[1],o[0]};
    for(j=0;j<4;j++)s[j]+=alpha*(sensors[j]-s[j]);
    s[4]+=1;
    double phase=s[4]/p[13];
    if(phase>1.)phase=1.;
    double pitch=clip1(dead(s[0],p[17]),.18),roll=clip1(dead(s[1],p[17]),.15);
    double gyro=clip1(dead(s[2],p[18]),1.5);
    double p0=clip1(pitch*p[5]+gyro*p[6],.24);
    double p1=clip1(pitch*p[7]+gyro*p[8],.22);
    double p2=clip1(pitch*p[9]+gyro*p[10],.22);
    double gx=dead(s[3],p[18]);
    double r0=clip1(roll*p[11]+gx*p[14],.13);
    u[0]=p[19]*phase;u[9]=-u[0];u[7]=0;
    u[1]=p[0]*phase+r0;u[10]=-p[0]*phase+r0;
    u[2]=p[1]*phase+p1;u[11]=-u[2];
    double knee=clip1(pitch*p[20],.12);
    u[3]=p[2]*phase+knee;u[12]=-u[3];
    u[4]=p[3]*phase+p2;u[13]=-u[4];
    u[5]=p[4]*phase+p0;u[6]=p[15]*phase;
    u[8]=clip1(roll*p[16],.24);
}

/* Quiet standing. A low-pass estimate of the local resting attitude
   absorbs quasi-static load, with high bandwidth feedback when disturbed. */

static void hold(const double *p,double*s,const double *o,double*u){
    double adjusted[6];
    int j;
    double pitch=o[3],roll=-o[4];
    double vals[4]={pitch,roll,o[1],o[0]};
    for(j=0;j<4;j++)s[j]+=p[12]*(vals[j]-s[j]);
    s[4]+=1.;
    double phase=s[4]/p[13];
    if(phase>1.)phase=1.;
    double power=s[2]*s[2]+s[3]*s[3];
    double dev1=s[0]-s[5],dev2=s[1]-s[6];
    double activity=dev1*dev1+dev2*dev2+p[22]*power;
    if(activity>p[21]*p[21] || s[4]<30.)s[7]=1.;
    else s[7]*=p[23];
    for(j=0;j<2;j++){
        double v=s[j]-s[5+j];
        double alpha=p[24];
        if(s[4]<25.)alpha=.12;
        s[5+j]+=alpha*v;
        adjusted[j]=s[5+j]+s[7]*(s[j]-s[5+j]);
        adjusted[j+2]=s[7]*s[j+2];
    }
    double r=dead(adjusted[0],p[17]);
    double q=dead(adjusted[1],p[17]);
    double g=dead(adjusted[2],p[18]);
    double gx=dead(adjusted[3],p[18]);
    pitch=clip1(r,.18);
    roll=clip1(q,.15);
    double gyro=clip1(g,1.5);
    double p0=clip1(pitch*p[5]+gyro*p[6],.24);
    double p1=clip1(pitch*p[7]+gyro*p[8],.22);
    double p2=clip1(pitch*p[9]+gyro*p[10],.22);
    double r0=clip1(roll*p[11]+gx*p[14],.13);
    double knee=clip1(pitch*p[20]+p[25]*gyro,.12);
    u[0]=p[19]*phase;u[7]=0;
    u[1]=p[0]*phase+r0;
    u[2]=p[1]*phase+p1;
    u[3]=p[2]*phase+knee;
    u[4]=p[3]*phase+p2;
    u[5]=p[4]*phase+p0;u[6]=p[15]*phase;
    u[8]=clip1(roll*p[16],.24);
    for(j=0;j<9;j++){
        double e=u[j]-s[8+j];
        double gap=p[26]*(1.-s[7]);
        s[8+j]+=dead(e,gap);
        u[j]=s[8+j];
    }
    u[9]=-u[0];u[10]=u[1]-2.*p[0]*phase;u[11]=-u[2];u[12]=-u[3];u[13]=-u[4];
}



static void estimate(const double*p,double*s,const double*o,double rate){
    int i,j,n=(int)p[11];
    double z[80],a,b,c,dy=0,dw=0;
    const double *scale=p+CFG+52+ROW*((int)p[0]+(int)p[1]);
    const double *g=scale+n;
    for(i=0;i<49;i++)z[i]=o[i];
    z[5]+=1.;
    if(n>49){
        for(i=0;i<3;i++)z[49+i]=o[i]-s[128+i];
        for(i=20;i<34;i++)z[52+i-20]=o[i]-s[128+i];
        if(n>66)for(i=34;i<48;i++)z[66+i-34]=o[i]-s[128+i];
        for(i=0;i<48;i++)s[128+i]=o[i];
    }
    if(s[2]>20.){
        for(i=0;i<n;i++)z[i]*=scale[i];
        dy=*g++;dw=*g++;
        for(i=0;i<n;i++){dy+=z[i]*(*g++);dw+=z[i]*(*g++);}
        for(i=0;i<n;i++){
            a=b=0.;
            for(j=i;j<n;j++){a+=z[j]*(*g++);b+=z[j]*(*g++);}
            dy+=a*z[i];dw+=b*z[i];
        }
    }
    s[15]=dy;s[16]=dw;
    double fade=(s[2]-30.)/50.;
    if(fade>1.)fade=1.;
    if(fade<0.)fade=0.;
    s[17]=fade;s[18]=p[16];
    s[6]+=p[16]*(fade*dw-s[6]);
    s[7]+=p[17]*(fade*dy-s[7]);
    double err=bound(s[6],-.08,.08);
    s[0]+=.02*(rate+p[12]*err);
    c=bound(s[0],-.35,.35);
    double vx=o[48]*.74;
    s[8]+=.02*(vx*c+p[13]*s[7]);
    s[8]=bound(s[8],-.6,.6);
}



static void brake(double*u,const double*b,double c,double d,double k){
    double roll=(b[0]*c+b[1]*d)*k;
    double hip=(b[2]*c+b[3]*d)*k;
    double knee=(b[4]*c+b[5]*d)*k;
    double ankle=(b[6]*c+b[7]*d)*k;
    double yaw=(b[8]*c+b[9]*d)*k;
    u[0]+=yaw;u[9]+=yaw;
    u[1]+=roll+k*b[10];u[10]+=roll-k*b[10];
    u[2]+=hip+k*b[11];u[11]+=hip-k*b[11];
    u[3]+=knee+k*b[12];u[12]+=knee-k*b[12];
    u[4]+=ankle+k*b[13];u[13]+=ankle-k*b[13];
    u[5]+=b[14]*k;
    u[8]+=(b[15]*c+b[16]*d)*k;
}

/* Motion supervisor: saturations are part of the regulator, before the
   external adapter and independent joint-limit audit. Inputs in SI units. */
static int primary(const double*p,double*s,const double*o,double*u){
    int i,walk=o[48]>.05;
    for(i=0;i<61;i++)if(!(fabs(o[i])<1e4))return 1;
    double x[52];
    for(i=0;i<48;i++)x[i]=o[i];
    x[5]+=1.;
    double den=bound(o[4]*o[4]+o[5]*o[5],.6,1.4);
    double rate=-(o[1]*o[4]+o[2]*o[5])/den;
    s[1]+=.13*(rate-s[1]);
    s[2]=walk?s[2]+1.:0.;
    s[3]=walk?0.:s[3]+1.;
    s[4]+=1.;
    if(walk){
        s[5]=1.;
        if(p[11]>0.)estimate(p,s,o,rate);
        else s[0]+=.02*rate;
    }else{
        s[0]+=.02*rate;
        s[6]=s[7]=s[8]=s[9]=0.;
        if(s[3]>50. && s[5])s[0]*=.95;
    }
    double correction=p[3]-p[4]*s[0]-p[5]*s[1]-p[14]*s[8]-p[15]*s[7];
    double v=o[48]*p[6]+p[7];
    double blend=(s[2]-35.)/60.;
    if(blend<0.)blend=0.;
    if(blend>1.)blend=1.;
    double side=p[8]-p[54]*s[7]-p[55]*s[8];
    side=bound(side,-.055,.055);
    x[48]=walk?v+blend*p[53]:0.;
    x[49]=walk?side:0.;
    x[50]=walk?bound(correction,-p[9],p[9]):0.;
    x[51]=1.;
    if(!walk && !s[5] && p[10]>0.){
        if(p[10]>1.5)hold(p+64,s+32,o,u);
        else quiet(p+64,s+32,o,u);
        return allocate(u);
    }
    linear(p,walk,x,u);
    if(allocate(u))return 1;
    if(walk){
        for(i=0;i<14;i++){
            double smooth=i>=5 && i<=8?p[57]:p[56];
            u[i]+=smooth*(o[34+i]-u[i]);
        }
        for(i=7;i>0;i--)s[181+i]=s[180+i];
        s[181]=u[3]+u[12];
        s[190]=(s[181]+s[182])*.63;
        s[191]=(s[187]+s[188])*.63;
    }else if(s[5] && p[18]>0. && s[3]<=15.){
        double t=s[3]-1.;
        double a=(6.-t)*.36;
        double b=(14.-t)*.15;
        if(a>1.)a=1.;if(a<0.)a=0.;
        if(b>1.)b=1.;if(b<0.)b=0.;
        b*=1.-a;
        brake(u,p+19,s[190],s[191],a);
        brake(u,p+36,s[190],s[191],b);
    }
    return allocate(u);
}

/* Additional damping as the legs settle after a stop request.
   Both gravity and rate are filtered onboard signals. */
static int stepper(const double*p,double*s,const double*o,double*u){
    int walk=o[48]>.05;
    double v[61];
    for(int i=0;i<61;i++)v[i]=o[i];
    if(walk && p[63]>0.){
        double w=(34.-s[2])/15.;
        if(w>1.)w=1.;
        if(w<0.)w=0.;
        if(p[63]>o[48])v[48]+=w*(p[63]-o[48]);
    }
    int result=primary(p,s,v,u);
    if(result)return result;
    s[200]+=.31*(o[3]-s[200]);
    s[201]+=.31*(o[1]-s[201]);
    if(!walk && s[5]){
        double blend=(s[3]-p[60])*.1;
        if(blend<0.)blend=0.;
        if(blend>1.)blend=1.;
        double pitch=dead(s[200],p[91]);
        double rate=dead(s[201],.025);
        double ankle=p[58]*pitch+p[59]*rate;
        ankle=clip1(ankle,.19);
        double hip=p[92]*pitch+p[93]*rate;
        hip=clip1(hip,.18);
        u[2]+=hip*blend;
        u[11]-=hip*blend;
        u[4]+=ankle*blend;
        u[13]-=ankle*blend;
        if(p[61]>0.){
            double standby[14];
            if(p[10]>1.5)hold(p+64,s+220,o,standby);
            else quiet(p+64,s+220,o,standby);
            double w=(s[3]-p[94])/p[95];
            if(w>1.)w=1.;if(w<0.)w=0.;
            for(int i=0;i<14;i++)u[i]+=w*p[61]*(standby[i]-u[i]);
        }
    }else if(walk){
        for(int i=220;i<240;i++)s[i]=0.;
    }
    if(p[62]>0.){
        for(int i=0;i<14;i++){
            double diff=u[i]-o[34+i];
            double inc=clip1(diff,p[62]);
            u[i]=o[34+i]+inc;
        }
    }
    return allocate(u);
}

/* Let the idle regulator acquire the upright operating point before
   the first stride, independent of how long the initial stand lasted. */
static int straight(const double*p,double*s,const double*o,double*u){
    if(s[301]<.5 && o[48]>.05 && p[2]>1.){
        s[300]+=1.;
        if(s[300]<p[2]){
            double a[61];
            for(int i=0;i<61;i++)a[i]=o[i];
            a[48]=0.;
            s[5]=1.;
            s[3]=100.;
            return stepper(p,s,a,u);
        }
    }
    if(o[48]>.05)s[301]=1.;
    else if(s[301]<.5)s[300]=0.;
    return stepper(p,s,o,u);
}

/* Twist-following controller. Inputs are the three body-frame commands.
   A bounded heading loop compensates repeatable turn bias from body yaw rate. */



static int omnistep(const double*p,double*s,const double*o,double*u){
    int i;
    for(i=0;i<61;i++)if(!(fabs(o[i])<1e4))return 1;
    double vx=o[48],vy=o[49],omega=o[50];
    int walk=fabs(vx)>.02 || fabs(vy)>.02 || fabs(omega)>.06;
    double x[52];
    for(i=0;i<48;i++)x[i]=o[i];
    x[5]+=1.;
    double den=bound(o[4]*o[4]+o[5]*o[5],.6,1.4);
    double rate=-(o[1]*o[4]+o[2]*o[5])/den;
    s[1]+=.12*(rate-s[1]);
    s[2]=walk?s[2]+1.:0.;
    s[3]=walk?0.:s[3]+1.;
    if(walk){
        s[5]=1.;
        s[0]+=.02*(omega-rate);
        s[0]=bound(s[0],-.38,.38);
    }else{
        s[0]=0.;
        if(!s[5] && p[13]>.5){
            hold(p+64,s+32,o,u);
            return allocate(u);
        }
    }
    double tx=vx*(vx<0.?p[4]:p[3]);
    double ty=vy*p[5]+(vx<-.04?-p[9]:(vx>.04?p[9]:0.));
    if(fabs(vy)>.025 && fabs(vx)<.02)tx+=p[17];
    if(fabs(vy)>.025 && vx<-.025)tx-=p[18];
    if(walk && s[2]<=10. && fabs(vx)<.02)tx+=p[16]*(11.-s[2])*.1;
    double turn=omega*p[6]+p[7]*(omega-s[1])+p[8]*s[0];
    if(vx>.04)turn+=p[10];
    if(vx<-.04)turn+=p[11];
    if(fabs(vy)>.04)turn+=p[12];
    x[48]=walk?bound(tx,-.35,.35):0.;
    x[49]=walk?bound(ty,-p[15],p[15]):0.;
    x[50]=walk?bound(turn,-1.95,1.95):0.;
    x[51]=1.;
    linear(p,walk,x,u);
    if(p[2]>0.){
        for(i=0;i<14;i++){
            double d=u[i]-o[34+i];
            double inc=bound(d,-p[2],p[2]);
            u[i]=o[34+i]+inc;
        }
    }
    return allocate(u);
}
static int plain(const double*p,double*s,const double*o,double*u){
    return omnistep(p,s,o,u);
}

/* Reflection in the sagittal plane. Gyroscope is an axial vector.
   The two physical legs have sign-opposed angular conventions. */
static void mirror14(const double*a,double*b){
    for(int i=0;i<5;i++){b[i]=-a[9+i];b[9+i]=-a[i];}
    b[5]=a[5];b[6]=a[6];b[7]=-a[7];b[8]=-a[8];
}
static int reflected(const double*p,double*s,const double*o,double*u){
    int flip=p[14]>0. && o[49]>.02;
    if(s[7]!=(double)flip){
        s[0]=-s[0];s[1]=-s[1];s[7]=(double)flip;
    }
    if(!flip)return plain(p,s,o,u);
    double b[61],a[14];
    for(int i=0;i<61;i++)b[i]=o[i];
    b[0]=-o[0];b[2]=-o[2];b[4]=-o[4];b[49]=-o[49];b[50]=-o[50];
    for(int j=6;j<=34;j+=14)mirror14(o+j,b+j);
    int r=plain(p,s,b,a);
    if(r)return r;
    mirror14(a,u);
    return allocate(u);
}

/* Keep gait active during deceleration, blend the last few swing phases
   toward double stance. Slow sign reversals are computed in the body frame
   before reflection, never by blending left and right joint coordinates. */
static int steer(const double*p,double*s,const double*o,double*u){
    int i;
    for(i=0;i<61;i++)if(!(fabs(o[i])<1e4))return 1;
    double w[61];
    for(i=0;i<61;i++)w[i]=o[i];
    int go=fabs(o[48])>.02||fabs(o[49])>.02||fabs(o[50])>.06;
    int was=s[20]>.5;
    s[20]=go?1.:0.;
    if(!go&&was){
        s[21]=s[23]<-.02?p[19]:p[20];
        s[22]=s[21];
    }
    if(go){
        s[21]=0.;
        for(i=0;i<3;i++){
            double x=o[48+i];
            if(was && p[21]>0.){
                double limit=(i==2?6.:1.)*p[21];
                double inc=clip1(x-s[23+i],limit);
                x=s[23+i]+inc;
            }
            s[23+i]=w[48+i]=x;
        }
        if(fabs(w[48])<.02&&fabs(w[49])<.02)w[48]+=p[22];
        if(fabs(w[48])<.02&&fabs(w[49])>.02&&s[2]<p[23])w[48]+=p[24];
    }else if(s[21]>0.){
        double f=s[21]/(s[22]+1.);
        if(p[25]>0.)f=f*p[25];
        for(i=0;i<3;i++)w[48+i]=s[23+i]*f;
        s[21]-=1.;
    }
    return reflected(p,s,w,u);
}

/* Pitch tracking for roll-through in recovery. Shared command for the
   symmetric hip, knee, ankle, neck and head. Time relative to last key. */
static void landing(const double*p,int t,const double*o,double*u){
    int j=t-(int)(p[1]*p[2])+6;
    if(j<0||j>=40)return;
    const double*ref=p+160+j*2;
    double e=o[3]-ref[0];
    double r=(o[1]-ref[1])*.06;
    if(e<-.22)e=-.22;if(e>.22)e=.22;
    if(r<-.19)r=-.19;if(r>.19)r=.19;
    const double*a=p+120;
    double h=(j-3.)/10.;
    int k=h<0.?0:(h>=3.?2:(int)h);
    double f=h-k;
    if(f<0.)f=0.;if(f>1.)f=1.;
    double taper=j<4?(j+1.)*.25:(j>31?(40.-j)/9.:1.);
    static const double lo[5]={-1.06,-1.49,-1.60,-1.81,-1.80};
    static const double hi[5]={1.91,1.50,.72,.65,1.12};
    for(int i=0;i<5;i++){
        const double*g=a+k*10+2*i;
        double x=e*g[0]+r*g[1];
        double y=e*g[10]+r*g[11];
        double v=taper*(x+f*(y-x));
        if(v<-.30)v=-.30;if(v>.30)v=.30;
        u[i+2]+=v;
        if(u[i+2]<lo[i])u[i+2]=lo[i];
        if(u[i+2]>hi[i])u[i+2]=hi[i];
        if(i<3)u[i+11]=-u[i+2];
    }
}

/* Recovery primitive for separate recumbent-state experiments. Timing in
   20 ms ticks. Guards for permission, data health and retry count are outside. */

static void keypose(const double*p,int k,double*out){
    for(int j=0;j<14;j++)out[j]=0.;
    if(k<0)return;
    const double *a=p+64+8*k;
    out[0]=a[0];out[1]=a[1];out[2]=a[2];out[3]=a[3];out[4]=a[4];
    out[5]=a[5];out[6]=a[6];out[7]=a[7];
    for(int j=0;j<5;j++)out[9+j]=-out[j];
}
static int recovery(const double*p,double*s,const double*o,double*u){
    int t=(int)s[0]++-(int)p[0];
    int steps=(int)p[1],cycles=(int)p[2];
    double a[14],b[14];
    if(t<0){for(int i=0;i<14;i++)u[i]=0.;return 0;}
    if(t>=steps*cycles){
        if(s[68]<1.)s[68]=40.;
        hold(p+16,s+64,o,b);
        keypose(p,cycles-1,a);
        double f=(t-steps*cycles+1.)/p[3];if(f>1.)f=1.;
        for(int i=0;i<14;i++)u[i]=a[i]+(b[i]-a[i])*f;
    }else{
        int k=t/steps;
        double f=(t-k*steps+1.)/steps;
        f=f*f*(3.-2.*f);
        keypose(p,k-1,a);keypose(p,k,b);
        for(int i=0;i<14;i++)u[i]=a[i]+(b[i]-a[i])*f;
    }
    for(int i=0;i<14;i++){
        if(i==0 && p[5]>.5)landing(p,t,o,u);
        double err=u[i]-s[10+i];
        double inc=clip1(err,p[4]);
        u[i]=s[10+i]+inc;
        s[10+i]=u[i];
    }
    return 0;
}

/* Roll towards supine, return to neutral then re-check actual attitude.
   Positive roll gravity selects the unmirrored maneuver. */
static void flip_pose(const double*x,double*y){
    for(int j=0;j<5;j++){y[j]=-x[9+j];y[9+j]=-x[j];}
    y[5]=x[5];y[6]=x[6];y[7]=-x[7];y[8]=-x[8];
}
static void roll_step(const double*p,int t,int flip,double*prev,double*u){
    int n=(int)p[0],d=(int)p[1],k=t/d;
    double f=(t-k*d+1.)/d,z[14],raw[14];
    f=f*f*(3.-2.*f);
    for(int j=0;j<14;j++){
        double a=(k>0&&k<=n)?p[4+(k-1)*14+j]:0.;
        double b=(k<n)?p[4+k*14+j]:0.;
        z[j]=a+f*(b-a);
    }
    if(flip)flip_pose(z,raw);
    else for(int j=0;j<14;j++)raw[j]=z[j];
    for(int j=0;j<14;j++){
        double diff=raw[j]-prev[j];
        u[j]=prev[j]+clip1(diff,p[2]);
        prev[j]=u[j];
    }
}

/* Standalone get-up state machine. No contact truth, phase labels, or
   ground-truth clearance in observations. Caller supplies measured bus health
   and a separate clearance interlock on EVERY tick. No retry after failure. */
enum GuardPhase { NORMAL, FALLEN, NEUTRAL, ROLL, VERIFY_BACK, RISE, RECOVERED, LOCKOUT };
enum GuardReturn { APPLIED, WAIT_NO_WRITE, FAULT_NO_WRITE };
enum GuardFlag { FRESH=1, ALL_AXES=2, CHECKSUM_OK=4, WRITE_OK=8, TIMELY=16,
                 ENABLE_RISE=32, CLEAR=64, HEALTH=31, REQUIRED=127 };
static int lockout(double*g,int reason){
    g[0]=LOCKOUT;
    g[9]=reason;
    return FAULT_NO_WRITE;
}
#include <string.h>
/* Inspect the binary64 exponent explicitly. Some TCC builds treat
   unordered x87 comparisons as in range when only fabs(x)<bound is used. */
static int valid_number(double x){
    unsigned long long bits;
    memcpy(&bits,&x,8);
    if(((bits>>52)&2047ULL)==2047ULL)return 0;
    return fabs(x)<1e4;
}
static int check_input(const double*o,int flags){
    if((flags&HEALTH)!=HEALTH)return 0;
    for(int i=0;i<61;i++)if(!valid_number(o[i]))return 0;
    double r=o[3]*o[3]+o[4]*o[4]+o[5]*o[5];
    if(r<.64||r>1.44)return 0;
    for(int i=0;i<14;i++)if(fabs(o[6+i])>3.5||fabs(o[34+i])>3.5)return 0;
    return 1;
}
static int detect(double*g,const double*o,int flags){
    if(g[0]==LOCKOUT)return FAULT_NO_WRITE;
    if(!check_input(o,flags))return lockout(g,1);
    double norm=sqrt(o[3]*o[3]+o[4]*o[4]+o[5]*o[5]);
    double upright=-o[5]/norm;
    if(g[0]==NORMAL){
        g[8]=upright<.755?g[8]+1.:0.;
        if(g[8]<2. && upright>.68)return APPLIED;
        g[0]=FALLEN;
        g[1]=0.;
        for(int i=0;i<14;i++)g[16+i]=o[34+i];
    }
    if(g[0]==FALLEN){
        double rate=o[0]*o[0]+o[1]*o[1]+o[2]*o[2];
        if((flags&REQUIRED)!=REQUIRED || rate>.49 || upright>.59){
            g[1]=0.;
            return WAIT_NO_WRITE;
        }
        if(++g[1]<12.)return WAIT_NO_WRITE;
        g[0]=NEUTRAL;
        g[1]=0.;
        g[2]=1.; /* only attempt */
    }
    if((flags&REQUIRED)!=REQUIRED)return lockout(g,2);
    if(++g[3]>440. && g[0]!=RECOVERED)return lockout(g,3);
    if(g[0]==RECOVERED && upright<.85)return lockout(g,4);
    return APPLIED;
}
/* Input block: 76 doubles for prone roll, 76 lateral, 120 rise.
   The recumbent route always exits into a stationary hold. */
static int get_up(const double*p,double*g,const double*o,double*u){
    const double*back=p+152;
    int t=(int)g[1]++;
    if(g[0]==NEUTRAL || g[0]==VERIFY_BACK){
        for(int i=0;i<14;i++){
            double step=clip1(g[16+i],.075);
            g[16+i]-=step;
            u[i]=g[16+i];
        }
        if(t<44)return APPLIED;
        double rate=o[0]*o[0]+o[1]*o[1]+o[2]*o[2];
        if(rate>.64 && t<74)return APPLIED;
        if(rate>.64)return lockout(g,5);
        if(o[3]<-.925){
            g[0]=RISE;
            g[1]=0.;
        }else if(g[0]==NEUTRAL && (o[3]>.84||fabs(o[4])>.72)){
            g[0]=ROLL;
            g[1]=0.;
            g[4]=o[3]>.84?0.:1.;
            g[5]=(g[4]>.5 && o[4]<0.)?1.:0.;
        }else return lockout(g,6);
        return APPLIED;
    }
    if(g[0]==ROLL){
        const double*r=p+(g[4]>.5?76:0);
        roll_step(r,t,(int)g[5],g+16,u);
        if(t+1>=(int)((r[0]+1.)*r[1])){
            g[1]=0.;
            g[0]=VERIFY_BACK;
        }
        return APPLIED;
    }
    if(g[0]==RISE||g[0]==RECOVERED){
        int status=recovery(back,g+64,o,u);
        if(status)return lockout(g,7);
        if(g[0]==RISE && t>=back[1]*back[2]+back[3]){
            double r=o[3]*o[3]+o[4]*o[4];
            double w=o[0]*o[0]+o[1]*o[1]+o[2]*o[2];
            if(o[5]<-.94 && r<.019 && w<.25)g[6]+=1.;else g[6]=0.;
            if(g[6]>=50.)g[0]=RECOVERED;
            else if(t>back[1]*back[2]+back[3]+110.)return lockout(g,8);
        }
        return APPLIED;
    }
    return lockout(g,9);
}

/* Dead reckoning from angular rate and gravity in body coordinates.
   Constant design horizon (seconds), never use injected timing information.
   s[104:124] is local to the steering regulator. */
static void forecast(const double*o,double tau,double dtq,double*v){
    for(int i=0;i<61;i++)v[i]=o[i];
    double d[3]={o[2]*o[4]-o[1]*o[5],o[0]*o[5]-o[2]*o[3],o[1]*o[3]-o[0]*o[4]};
    for(int j=0;j<3;j++){
        double h=d[j]*tau;
        if(h>.05)h=.05;if(h<-.05)h=-.05;
        v[3+j]+=h;
    }
    for(int j=0;j<14;j++){
        double h=o[j+20]*dtq;
        if(h>.055)h=.055;if(h<-.055)h=-.055;
        v[6+j]+=h;
    }
}
static int guarded_turn(const double*p,double*s,const double*o,double*u){
    double*x=s+104;
    int move=fabs(o[48])>.02||fabs(o[49])>.02||fabs(o[50])>.06;
    double v[61],future[61];
    forecast(o,.043,.012,future);
    double a=future[3],b=future[4];
    double mag=sqrt(a*a+b*b);
    double lean=o[3]*(a-o[3])+o[4]*(b-o[4]);
    double risk=(mag-p[28])*26.;
    if(risk>1.)risk=1.;if(risk<0.)risk=0.;
    if(lean<0.)risk*=.4;
    x[0]=move?x[0]+1.:0.;
    x[1]=move?0.:x[1]+1.;
    if(move)x[2]=1.;
    if(!x[2])return steer(p,s,o,u);
    double knees=future[9]+future[18];
    double phase=fabs(knees);
    if(phase>.5)phase=.5;
    double region=p[29]+(1.-p[29])*risk;
    forecast(o,p[26]*region,p[27]*region,v);
    if(risk>.05)x[7]+=1.;
    if(move && o[48]<-.03 && x[0]<42. && p[30]>0.){
        if(phase>.20)x[3]=1.;
        /* Reweight when the first transfer is weak or the trunk falls back. */
        double back=(-a-.035)*16.;
        if(back>1.)back=1.;if(back<0.)back=0.;
        if(!x[3] && x[0]>16. && x[0]<30. && back<.5)back=.5;
        double f=p[30]*back;
        v[48]*=1.-f;v[49]*=1.-f;
        if(!x[3] && x[0]>16. && x[0]<29.)v[49]+=p[31];
        if(f>.01)x[8]+=1.;
    }
    if(move){
        x[4]=o[48];x[5]=o[49];x[6]=o[50];
        x[9]=0.;
    }else{
        x[3]=0.;
        if(x[1]==1.){
            double t=p[32]*phase*2.+p[33]*risk;
            if(t>9.)t=9.;
            x[9]=(int)(t+.5);x[10]=x[9];
        }
        if(x[9]>.5){
            double f=x[9]/(x[10]+1.);
            v[48]=f*x[4]*.68;v[49]=f*x[5]*.68;v[50]=f*x[6]*.68;
            x[9]-=1.;
            x[11]+=1.;
        }
        /* One brief corrective placement. Keep regular braking and the
           measured stop deadline in force, even when an extra step is taken. */
        if(p[34]>.0 && x[1]>4. && x[1]<32. && x[12]==0. && mag>p[35] && lean>0.){
            x[12]=p[34];x[13]=a;x[14]=b;x[15]+=1.;
        }
        if(x[12]>0.){
            v[48]=bound(1.35*x[13],-.11,.11);
            v[49]=bound(1.2*x[14],-.075,.075);
            x[12]-=1.;
            if(x[12]<.5)x[12]=-1.;
        }
    }
    if(move)x[12]=0.;

    if(!move){x[18]=0.;x[20]=0.;}
    if(move && p[46]>0.){
        double vx=v[48],vy=v[49],w=v[50];
        double ax=fabs(vx),ay=fabs(vy),aw=fabs(w);
        /* Maintain small reverse starts within the operating range. */
        if(vx<-.035 && ax<.145 && ay<.04){
            double f=1.-ax/.145;
            vx-=p[49]*f;
        }
        if(ay>.035 && ay<.16)vy*=1.+p[50]*(.16-ay)/.12;
        /* Reserve leg stroke for each component of a combined command.
           Avoid simultaneous saturation of the forward, lateral and yaw axes. */
        double m=sqrt(vx*vx+vy*vy);
        double a=m>p[46]?p[46]/m:1.;
        if(ax>.045 && ay>.045 && aw>.34){
            double load=ax+ay+.075*aw;
            if(load>p[47]){
                double r=p[47]/load;
                if(r<a)a=r;
            }
        }
        if(a<1.){
            x[17]+=1.;
            double correction=1.-a;
            if(vx>0.)vx*=1.-correction*p[48];
            else vx*=a;
            vy*=1.-correction*(2.-p[48]);
            w*=1.-correction*p[51];
        }

        /* Track lateral reversals and short diagonal manoeuvres. Hold a
           bounded boost after change of sign, remove it as stance changes. */
        if(vy*x[20]<-.0016)x[18]=p[54];
        if(vy*vy>.0016)x[20]=vy;
        if(x[18]>0.){
            vy*=1.+p[53]*x[18]/p[54];
            x[18]-=1.;
        }
        if(vx<-.04 && ay>.04 && ax+ay<.31)vy*=1.+p[52];
        /* At high positive speeds, limit the residual momentum before
           entering a turn, within the combined-demand envelope. */
        if(vx>.05 && ax+ay>.32 && aw>.55){
            vx*=p[55];vy*=p[56];w*=p[57];
        }

        /* Steering metadata p[58:64]. x[21:24] stores transient counters,
           relative to s+104. Braking helper state fits in 128 doubles. */
        if(p[58]>0.){
            if(x[0]<=1.)x[21]=0.;
            if(s[20]>.5 && vx<-.045 && s[23]>.055 && x[21]<=0.)x[21]=p[58];
            if(x[21]>0.){
                double f=bound(x[21]/p[58],0.,1.);
                f*=1.-p[62]+p[62]*risk;
                vx*=1.-p[59]*f;
                vy*=1.-p[60]*f;
                w*=1.-p[61]*f;
                x[21]-=1.;
            }
            /* Optional low slew at the start of large angular reversals. */
            if(p[63]>0. && s[20]>.5 && fabs(w-s[25])>.15){
                w=s[25]+clip1(w-s[25],p[63]);
            }
        }
        v[48]=vx;v[49]=vy;v[50]=w;
    }
    int status=steer(p,s,v,u);
    if(status)return status;

    if(!move && x[1]<=65. && p[42]>0. && x[9]<=0. && x[12]<=0.){
        double weight=p[43]+(1.-p[43])*risk;
        if(weight>0.){
            double alt[14],features[52];
            for(int i=0;i<48;i++)features[i]=v[i];
            features[5]+=1.;
            features[48]=features[49]=features[50]=0.;
            features[51]=1.;
            linear(p+(int)p[42],0,features,alt);
            for(int i=0;i<14;i++){
                if(i>=5 && i<=8 && p[45]<.5)continue;
                double dv=alt[i]-u[i];
                if(dv>p[44])dv=p[44];
                if(dv< -p[44])dv=-p[44];
                u[i]+=weight*dv;
            }
            x[16]+=1.;
        }
    }
    if(!move && x[1]<48. && p[36]!=0.){
        double f=p[36]*risk;
        double e=a*f;
        double roll=b*f;
        double hip=clip1(p[37]*e,.07);
        double knee=clip1(p[38]*e,.06);
        double ankle=clip1(p[39]*e,.09);
        double neck=clip1(p[40]*e,.08);
        double side=clip1(p[41]*roll,.06);
        u[2]+=hip;u[11]-=hip;u[3]+=knee;u[12]-=knee;
        u[4]+=ankle;u[13]-=ankle;u[5]+=neck;u[1]+=side;u[10]+=side;
    }
    for(int i=0;i<14;i++){
        double dv=u[i]-o[34+i];
        if(dv>p[2])u[i]=o[34+i]+p[2];
        if(dv< -p[2])u[i]=o[34+i]-p[2];
    }
    return allocate(u);
}

/* Portable 50 Hz controller. The caller owns a zeroed 4096-double state,
   immutable validated constants, 61 sensor/command values and 14 raw targets.
   Only a zero status authorizes target use. Always check the caller interlocks.
   State 0..159 is reserved for safety, 160..479 gait, 500..579 direction. */

static void inside(double*s,double*u,double scale){
    static const double lo[14]={-.436,-.296,-1.112,-1.565,-1.674,-1.919,-1.919,-2.966,-.348,-.523,-.470,-2.028,-1.575,-.768};
    static const double hi[14]={.523,.470,2.028,1.575,.768,.697,1.221,2.966,.348,.436,.296,1.112,1.565,1.674};
    const double gap=0.02;
    for(int j=0;j<14;j++){
        double z=u[j]*scale;
        if(z<lo[j]+gap || z>hi[j]-gap){
            double next=bound(z,lo[j]+gap,hi[j]-gap);
            double diff=fabs(z-next);
            if(diff>s[799])s[799]=diff;
            s[800+j]+=1.;
            u[j]=next/scale;
        }
    }
}
API int duck_step(const double*p,double*s,const double*o,double*u,int flags){
    if(s[900]>0.)return lockout(s,19);
    s[900]=-1.;
    int result=detect(s,o,flags);
    if(result)return result;
    if(s[0]!=NORMAL){
        result=get_up(p+8,s,o,u);
        if(result)return result;
    }else{
        int steering=fabs(o[49])>.02||fabs(o[50])>.06||o[48]<-.02;
        int rest=fabs(o[48])<=.02&&!steering;
        if(steering && !s[590]){
            s[590]=1.;
            if(s[592]>0.){
                for(int j=0;j<3;j++)s[523+j]=s[594+j];
                s[520]=1.;
            }
        }
        s[591]=rest?s[591]+1.:0.;
        s[592]=rest?0.:s[592]+1.;
        for(int j=0;j<3;j++)s[594+j]=o[48+j];
        if(s[590]){
            result=guarded_turn(p+(int)p[1],s+500,o,u);
            if(s[591]>=100. && p[2]>.5){
                /* Re-enter straight idle without discarding the actual last command. */
                for(int i=160;i<580;i++)s[i]=0.;
                s[165]=1.;
                s[163]=100.;
                s[461]=1.;
                s[590]=0.;
            }

        }else{
            result=straight(p+(int)p[0],s+160,o,u);
            if(!result && p[2]<-.5){
                int mode=(int)(-p[2]);
                if(!rest){
                    s[715]=1.;s[716]=0.;
                }else if(s[715] && ++s[716]<=65.){
                    double t=s[716],a[14],b[128]={0};
                    b[5]=1.;b[105]=t-1.;b[106]=1.;
                    if(guarded_turn(p+(int)p[1],b,o,a))return lockout(s,20);
                    double angle=fabs(o[3]+.043*o[1]);
                    double risk=bound((angle-.032)*28.,0.,1.);
                    double weight=1.;
                    if(mode==2)weight=.45;
                    if(mode==3)weight=.78;
                    if(mode==4)weight=risk;
                    if(mode==5)weight=.36+.64*risk;
                    if(mode==6)weight=bound((t-4.)/6.,0.,1.);
                    if(mode==7)weight=bound((t-10.)/8.,0.,1.);
                    if(mode==8)weight=bound((23.-t)/9.,0.,1.);
                    if(mode==9)weight=bound((13.-t)/7.,0.,1.);
                    if(mode==10)weight=.24;
                    if(mode==11)weight=.80*bound((t-4.)/6.,0.,1.);


                    if(mode>=24){
                        int idx=mode-24;
                        /* Apply a brief stabilising correction before the delayed
                           pose catches up. Do not keep forcing a step once safe. */
                        double a0=idx%3==0?.32:(idx%3==1?.67:.94);
                        int kind=idx/3;
                        double k=kind%3==0?1.:(kind%3==1?3.:6.);
                        double scale=bound((k+2.-t)/2.,0.,1.);
                        double g=bound((angle-.029)*25.,0.,1.);
                        if(kind>=3){
                            double exp=bound((fabs(o[3]+.075*o[1])-.024)*24.,0.,1.);
                            if(exp>g)g=exp;
                        }
                        weight=a0*scale;
                        if(g>weight)weight=g;
                    }else if(mode>=12){
                        if(t==1.){
                            double phase=fabs(o[9]+o[18]);
                            double motion=fabs(o[23]+o[32]);
                            s[720]=bound(phase*2.8,0.,1.);
                            s[721]=bound(motion*.13,0.,1.);
                            s[722]=bound(fabs(o[1])*.63,0.,1.);
                            s[723]=bound(fabs(o[3]+.045*o[1])*16.,0.,1.);
                            s[724]=bound(fabs(o[4]-.045*o[0])*15.,0.,1.);
                            s[725]=0.;
                        }
                        double f=s[720];
                        if(mode==13)f=1.-s[720];
                        if(mode==14)f=s[721];
                        if(mode==15)f=1.-s[721];
                        if(mode==16)f=s[722];
                        if(mode==17)f=s[723];
                        if(mode==18)f=s[724];
                        if(mode==19)f=.5*(s[721]+s[720]);
                        if(mode==20)f=.5*(s[722]+s[723]);
                        if(mode==21)f=.05;
                        if(mode==22)f=.16;
                        if(mode==23)f=.32;
                        if(risk>s[725])s[725]=risk;
                        if(f<s[725])f=s[725];
                        weight=.08+.92*f;
                    }
                    if(t>50.)weight*=(65.-t)/15.;
                    for(int k=0;k<14;k++)u[k]+=weight*(a[k]-u[k]);
                    result=allocate(u);
                }
            }
        }
        if(result)return lockout(s,10);
    }
    for(int i=0;i<14;i++)if(!valid_number(u[i]))return lockout(s,11);
    inside(s,u,1.);
    return APPLIED;
}
/* The basic simulator ABI assumes valid synchronous frames. Without an
   independent clearance signal the get-up interlock stays closed. */
API int control(const double*p,double*s,const double*o,double*u){
    return duck_step(p,s,o,u,HEALTH);
}
API void duck_reset(double*s){
    for(int i=0;i<4096;i++)s[i]=0.;
}

/* Episodic primitives. All targets are joint radians relative to home.
   t=0 on a fresh trigger. The caller must check bus, posture and space. */
static void postural_trim(const double*p,const double*o,double*u){
    double a=clip1(o[3],.17);
    double b=clip1(o[1],1.5);
    double c=clip1(o[4],.16);
    double d=clip1(o[0],1.5);
    for(int j=0;j<3;j++){
        double e=a*p[8+2*j]+b*p[9+2*j];
        double v=clip1(e,.13);
        u[j+2]+=v;u[11+j]-=v;
    }
    double e=c*p[14]-d*p[15];
    double v=clip1(e,.10);
    u[1]+=v;u[10]+=v;
    double h=a*p[16]+b*p[17];
    u[5]+=clip1(h,.15);
}
static void primitive(const double*p,double*s,int t,const double*o,double*u){
    int knots=(int)p[1];
    double at=(t+1.)*knots/p[0];
    if(at>knots)at=knots;
    int k=(int)at;
    if(k>=knots)k=knots-1;
    double f=at-k;
    f=f+ p[18]*(f*f*(3.-2.*f)-f);
    double z[14],a[14];
    if(t==0)for(int i=0;i<14;i++)s[40+i]=o[34+i]*p[5];
    for(int i=0;i<14;i++){
        double prev=k?p[64+(k-1)*14+i]:s[40+i];
        double next=p[64+k*14+i];
        z[i]=prev+(next-prev)*f;
    }
    if(p[4]>.5)flip_pose(z,a);
    else for(int i=0;i<14;i++)a[i]=z[i];

    if(p[23]>.5){
        double v[61];
        for(int i=0;i<61;i++)v[i]=o[i];
        double q=(t+1.-p[25])/p[26];
        double r=(p[27]-t+p[25])/p[26];
        if(q>r)q=r;
        if(q>1.)q=1.;if(q<0.)q=0.;
        v[3]-=p[24]*q;
        postural_trim(p,v,a);
    }else postural_trim(p,o,a);

    for(int i=0;i<14;i++)u[i]=a[i]/p[5];
}
static void handoff(const double*p,double*s,int t,const double*o,double*u){
    double a[14];
    if(t>=0 && !s[31]){
        s[4]=40.;
        s[31]=1.;
        for(int j=0;j<14;j++)s[54+j]=o[34+j];
    }
    hold(p+32,s,o,a);
    double f=t<0?1.:(t-p[0]+1.)/p[6];
    if(f>1.)f=1.;
    for(int j=0;j<14;j++){
        double v=a[j]/p[5];
        u[j]=s[54+j]*(1.-f)+v*f;
    }
}
static int bounded_motion(const double*p,const double*o,double*u){
    static const double lo[14]={-.43,-.29,-1.1,-1.55,-1.66,-1.90,-1.90,-2.93,-.34,-.51,-.46,-2.01,-1.56,-.76};
    static const double hi[14]={.51,.46,2.01,1.56,.76,.69,1.20,2.93,.34,.43,.29,1.1,1.55,1.66};
    for(int i=0;i<14;i++){
        double d=(u[i]-o[34+i])*p[5];
        double inc=clip1(d,p[3]);
        double v=o[34+i]*p[5]+inc;
        if(v<lo[i])v=lo[i];if(v>hi[i])v=hi[i];
        u[i]=v/p[5];
        if(!valid_number(u[i]))return 1;
    }
    return 0;
}
/* Constant affine feedback in each nearest sensor region.
   Explicit sit/rise flag or requested task phase where the task defines one.
   No temporal motion data, stored demonstration or teacher access. */
static void region_motion(const double*p,double*s,int t,const double*o,double*u){
    double z[52];
    for(int i=0;i<48;i++)z[i]=o[i];
    z[5]+=1.;
    if(t>0 && p[22]>0.){
        for(int i=0;i<14;i++)z[34+i]+=p[22]*(s[140+i]-z[34+i]);
    }
    z[48]=z[49]=z[50]=0.;
    if(p[20]==1.)z[48]=t<100?1.:0.;
    if(p[20]==2.){
        double phase=6.283185307179586*t/200.;
        z[48]=cos(phase);z[49]=sin(phase);
    }
    z[51]=1.;
    linear(p+64,1,z,u);
    for(int i=0;i<14;i++){
        s[140+i]=bound(u[i],-2.4,2.4);
        u[i]*=p[21];
    }
}

static int skill_tick(const double*p,double*s,int t,const double*o,double*u){
    if(t>=0 && t<(int)p[0] && p[20]>0.)region_motion(p,s,t,o,u);
    else if(t>=0 && t<(int)p[0])primitive(p,s,t,o,u);
    else handoff(p,s,t,o,u);

    /* Use gyro and gravity to adjust the final tuck and placement.
       The nominal final arc is -1.9 to -0.32 rad at 50Hz. */
    if(p[28]>0. && t>=33 && t<50){
        const double*v=p+(int)p[28];
        double x=(t-32.)/18.;
        double angle=-1.90+2.10*x-.52*x*x;
        double a=atan2(o[3],-o[5])-angle;
        double b=o[1]-(5.83-2.89*x);
        a=clip1(a,.40);b=clip1(b,3.0);
        double f=x*3.;
        int k=(int)f;
        if(k>2)k=2;
        f-=k;
        for(int j=0;j<5;j++){
            double prev=k?v[5*(k-1)+j]:0.;
            double bias=prev+f*(v[5*k+j]-prev);
            double correction=v[15+j]*a+v[20+j]*b;
            double z=bias+clip1(correction,.23)*x;
            u[j+2]+=z;
            if(j<3)u[11+j]-=z;
        }
    }

    if(p[29]>0. && t>=0 && t<(int)p[0]){
        if(t<100 && p[30]>0.){
            for(int j=0;j<14;j++){
                double d=u[j]-o[34+j];
                double reset=clip1(d,p[30]);
                u[j]=o[34+j]+reset;
            }
        }
        if(t>=(int)p[29]){
            double b[14];
            double *s0=s+184;
            if(s0[4]<1.)s0[4]=40.;
            hold(p+32,s0,o,b);
            double g=(t+1.-p[29])/p[31];
            if(g>1.)g=1.;
            g=g*g*(3.-2.*g);
            for(int j=0;j<14;j++)u[j]+=g*(b[j]-u[j]);
        }
    }

    if(p[29]==0. && p[30]>0. && t>=p[30] && t<p[0]+p[2]){
        double x[52],v[14];
        for(int j=0;j<48;j++)x[j]=o[j];
        x[3]+=clip1(o[1]*p[24],.05);
        x[4]-=clip1(o[0]*p[24],.05);
        x[5]+=1.;
        x[48]=x[49]=x[50]=0.;
        x[51]=1.;
        linear(p+(int)p[31],0,x,v);
        double w=(t+1.-p[30])/p[26];
        if(w>1.)w=1.;
        w*=p[25];
        if(t>=p[0]){
            double a=(p[0]+p[2]-t)/p[7];
            if(a>1.)a=1.;
            w*=a*a*(3.-2.*a);
        }
        for(int j=0;j<14;j++){
            double d=v[j]-u[j];
            double next=clip1(d,p[27]);
            u[j]+=w*next;
        }
    }
    return bounded_motion(p,o,u);
}

/* Explicit single-use action slots. Always apply the scale and head/leg EMA
   returned by duck_profile. The caller alone owns clear-space and mode consent.
   Reset only at a separately verified safe boundary. No automatic repetition. */
enum Slot { SITSTAND=1, CROUCH, IDLE_CHEST, GROUND_PICK, KICK_LEFT,
            KICK_RIGHT, HOP_STABLE, ROULADE, FROM_SEATED };
enum { ACTION_ARM=128, ACTION_READY=HEALTH|CLEAR|ACTION_ARM };
API int duck_profile(int slot,double *profile){
    if(!profile||slot<0||slot>FROM_SEATED)return -1;
    profile[0]=slot==CROUCH?.8:1.;
    profile[1]=slot==CROUCH?.5:1.;
    profile[2]=slot==CROUCH?.7:1.;
    return 0;
}
/* Validate package shape after the host has checked length and SHA-256.
   Gains are immutable little-endian IEEE 754 doubles. */
API int duck_check(const double*p,int n){
    if(!p || n<1600 || n>50000000)return 0;
    for(int i=0;i<n;i++){
        unsigned long long u;
        memcpy(&u,p+i,8);
        if(((u>>52)&2047ULL)==2047ULL || fabs(p[i])>1e8)return 0;
    }
    if(p[0]!=400.||p[4]!=n||p[6]!=1910001.||p[7]!=1.)return 0;
    int dir=(int)p[5];
    if(dir<1500||dir+8>=n||p[1]<550.||p[1]>=dir-148)return 0;
    static const int ticks[8]={200,175,200,140,25,25,60,50};
    int prev=dir+7;
    for(int j=0;j<8;j++){
        int at=(int)p[dir+j];
        int end=j<7?(int)p[dir+j+1]:n;
        if(at<=prev||end<at+64||end>n)return 0;
        if(p[at]!=ticks[j]||p[at+5]!=(j==1?.8:1.))return 0;
        prev=at;
    }
    return 1;
}
API int duck_action(const double*p,double*s,const double*o,double*u,int flags,int slot){
    if(s[0]==LOCKOUT)return FAULT_NO_WRITE;
    if(s[0]!=NORMAL||slot<1||slot>FROM_SEATED||s[900]<0.)return lockout(s,12);
    if(!check_input(o,flags)||(flags&ACTION_READY)!=ACTION_READY)return lockout(s,13);
    int seated=slot==FROM_SEATED;
    int id=seated?SITSTAND:slot;
    const double*q=p+(int)p[(int)p[5]+id-1];
    double r=o[3]*o[3]+o[4]*o[4]+o[5]*o[5];
    double upright=-o[5]/sqrt(r);
    if(s[900]==0.){
        if(upright<(seated?.82:.9))return lockout(s,14);
        s[900]=slot;
        s[901]=seated?100.:-50.;
    }
    if(s[900]!=slot)return lockout(s,15);
    int t=(int)s[901];
    if((t<0||id!=ROULADE)&&upright<(id==GROUND_PICK?-.08:.68))return lockout(s,16);
    if(t>=(int)q[0]+100 && upright<.96)return lockout(s,17);
    if(skill_tick(q,s+1024,t,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    if(t<(int)q[0]+100) s[901]+=1.;
    if(s[901]>=q[0]+100.)s[902]=1.;
    return APPLIED;
}
API int duck_finished(const double*s){
    return s[0]==NORMAL && s[902]>.5;
}


static const double feedback[4368]={
-0.050345890933302703,
0.47600585767274062,
0.4033696235598872,
0.42418522751182691,
0.21308323371564786,
0.23847116211697331,
0.14341596378222826,
-0.27951962500914795,
-0.79812851452502698,
0.010259412622550736,
0.091216884701480788,
0.16976396547868214,
-0.61311656454485142,
-0.34477405047352594,
0.0099474173901275137,
0.010967394631942972,
-0.0034463691622590993,
0.040587514330751674,
-0.027475671849671389,
0.0050504195775478416,
0.0063032624637295726,
-0.050683438834424617,
-0.033434270675623871,
0.01551512221235608,
0.055915551363122575,
-0.0063190727513932942,
0.029738028244760736,
0.006930269837130295,
0.024399429307384868,
-0.0021969994808257922,
0.0078581369337171504,
-0.02068587469002086,
0.06649059901241415,
-0.047499161623764198,
0.033787055624710211,
0.014704810548826209,
-0.0095148830838236043,
-0.023962067870339467,
0.018834437248305261,
-0.018300935776283396,
0.053120237532618735,
-0.046382329472551553,
-0.027550773344355527,
-3.3010006424307528e-05,
0.030987978872125187,
-0.025355480546324659,
0.021406223025390008,
0.0026821760525806322,
-0.0044100599777133018,
0.029909227870349091,
0.018265430738378684,
-0.0011380588147960596,
-0.0050090368628638244,
0.028641475313423599,
-0.015884973238978285,
0.015888810537243298,
0.20591809375571182,
0.6308423853753623,
-0.13573790197187013,
-1.0621261863801108,
0.38880603357301474,
-0.69776473981072396,
0.44246103094972022,
0.30414684210622445,
0.058195983463419219,
-0.15457837581496514,
-0.70358157895644746,
-0.11442243290637316,
0.771004666675288,
-0.51294238770058043,
-0.14171416759870464,
-0.11678338163054702,
-0.04663868858164575,
-0.3921937603360206,
0.13355235636934965,
-0.11474960356404283,
0.17357223398502272,
0.081344574362238464,
0.035775254503059802,
-0.017421196009194524,
-0.22995551112865556,
0.19741100779445517,
-0.38053323736861661,
-0.15618922243769695,
0.039036315072516869,
0.46588736200548103,
0.28062344813879747,
0.32871409938189178,
0.27771826470597882,
0.27829393519509105,
0.1971648034902472,
-0.3201461234719053,
-0.81482006097597481,
0.015443928546192051,
0.064287177589353803,
0.15908226383957255,
-0.72110031119546014,
-0.43126658714936328,
-0.035071718985684897,
-0.0051690903039321168,
0.015856711193391146,
0.17386614420634619,
0.037979881300378771,
-0.035226541654415994,
0.004722846423139874,
-0.0858643626284495,
-0.037468267672858893,
-0.019069712105707969,
0.037337943964008101,
0.19573172270179073,
0.069708707248688745,
0.049272391350615258,
-0.038348876165140218,
-0.16324649830668461,
0.042983650875870395,
0.034411976537330226,
-0.10777129406017832,
-0.012666416053114086,
0.0022121202271479685,
-0.0068658600555962469,
0.11019247312518322,
0.017237057618168627,
-0.2235848208484548,
0.14138301345908733,
0.1334418876344898,
0.07288479617322427,
-0.12868280770133428,
0.027338543891865429,
-0.072016282907104878,
-0.12600075745869133,
0.018095829129111958,
-0.0018938328722725292,
0.060594580759317111,
0.070942187383921218,
0.035998656404027857,
-0.051675421326000871,
-0.047246929099040519,
0.0022146355676008981,
-0.14068730948678831,
-0.052115961129892426,
0.058140394080084361,
0.072325418335573308,
0.0054628487447325874,
0.0091575784670880483,
-0.045464393623512574,
0.012313984999667068,
-0.1100060392672423,
-0.066023257110031652,
-0.0079885020455002544,
0.16043708486242705,
-0.10813611583117708,
0.035982771153657417,
0.23649879134009225,
0.056512197226071682,
-0.19299461018525441,
-0.095151034593903672,
-0.11188995985551095,
-0.12382856026931649,
-0.15854676899394379,
0.07566543439527687,
0.01779908011098175,
-0.047613193840695005,
0.060531838737372133,
-0.0030564264281409148,
0.087478735312928602,
-0.060563463911738342,
-0.20992452673118947,
0.049220782547325127,
-0.28613517105605013,
-0.24151844926600971,
0.0056723943421739817,
0.41572014299940047,
-0.38288664101040759,
0.15902567593124037,
-0.15631718441034928,
0.024256672491873636,
0.032885706779022902,
0.20028855498722556,
0.1667790037412632,
0.025047544796442171,
-0.029534774027491759,
0.56765828505066429,
-0.064942789921404342,
0.042230598404659418,
0.16658629969839525,
0.44476152337965136,
-0.027290209729285794,
-0.096734045107337227,
0.0072437073712059968,
0.085932078242263205,
0.057230189077605159,
0.11632062655905737,
-0.14863844611108604,
0.033813198822848715,
0.69101529191527455,
0.45568928044761986,
0.06559403427389518,
-0.099299674451492362,
0.021579170139887988,
-0.18199150990263208,
0.098855972310827919,
0.039608601270544296,
-0.042399401417540852,
0.0068296949454614928,
0.039374363818410238,
0.0020332703856302979,
-0.040140466056244543,
-0.00082045777606061315,
-0.22026352261766854,
0.05221461151470131,
0.13472816504722729,
-0.14329002354762665,
0.018953576370227421,
-0.4663237740084834,
-0.083464814608852675,
0.02618436511115722,
-0.067774483804285537,
-0.040023677997501339,
0.0015532900314378672,
-0.036657191752952019,
-0.30446424482854872,
0.031108508317537573,
-0.43249108793741947,
0.037792501402897707,
0.00062935087463842428,
0.048227411298747615,
-0.083900819554184172,
0.046964470171646344,
0.046102433470092859,
0.092056664156808105,
-0.090520848341432106,
-0.10330838221160762,
0.050956135645675353,
0.00074987912230105346,
-0.093562361782214581,
-0.067628012868087631,
0.18628293939040522,
-0.028904222770406211,
-0.19455325128902737,
-0.060777783231889662,
-0.16656919871566553,
-0.11097586867316883,
-0.13203100493675296,
0.069211438104315251,
-0.11653492852161006,
0.1339757765237162,
0.025696521959766884,
0.022576514024797691,
-0.15657455383597399,
-0.13008334829263746,
0.13132835884485441,
0.071355430740983772,
-0.11619557902881712,
-0.048725508276074567,
-0.11234563822765142,
-0.17890985463391587,
-0.029557483680992556,
0.050842541335306461,
-0.047043982627834401,
0.054970708147249976,
-0.033915373016058487,
-0.035817811946167732,
-0.048625156081590189,
-0.19569210632580578,
-0.047795902990359088,
0.060823227272987064,
0.054654194284560878,
-0.13642412807096418,
0.019516827047559734,
0.02733203833004462,
-0.070118174075319395,
-0.060807903425438174,
-0.03369794003587722,
-0.0032796928260522321,
0.0643898586728993,
0.094664022579378934,
0.18680893077025446,
0.028721195722291926,
-0.22273310174101826,
-0.011638808466144856,
0.0071393836422363986,
0.10234769234997652,
0.062672335811304852,
-0.16565340146538068,
0.09776443047780721,
0.019982801748064407,
0.11816710951723709,
0.12684642679546951,
-0.07789977229338764,
-0.21470081100639143,
-0.12234396531620519,
-0.20205109489536152,
-0.14148344478465991,
-0.24774367165909178,
-0.0050877684744977062,
-0.010380740630613797,
-0.00034220915109720208,
0.0087973709591805411,
-0.0048821751845155503,
0.0082583474033361276,
0.0036266152638389877,
-0.0071599633982650677,
-0.0048967294914408913,
-0.00023666683210458913,
-0.0014225282178238526,
-0.0092219816017581942,
0.0028308022590176765,
0.0022037629687278078,
-0.0014923850190370488,
-0.0046586895385195932,
0.0011840637498973568,
0.0035004593384193915,
-0.0016345813400735997,
-0.0017377874327072172,
0.0016414045091063467,
0.00072488629702803346,
-0.0076639418624842321,
0.00059984237333534523,
0.0030044439277074884,
0.0098522525946142785,
0.0053942561592371712,
0.0027495139735226959,
-0.0047698465894210531,
-0.0091428041856007631,
0.010610640808745023,
0.0020994328044737138,
-0.0075823565360261186,
-0.0041814647146497345,
-0.0024090095056966587,
0.010532290464590059,
0.00019152329427725778,
-0.00057826361000823693,
0.010390628053773136,
0.0037021197634908485,
-0.0043619876018155942,
-0.0015489177489525904,
-0.0011646208542351773,
-0.00479651699022993,
-0.0044936941330200224,
0.0058071583128687316,
-0.0021796943940867422,
0.0043375069936564441,
0.00070516351878994825,
-0.0088075502859771872,
-0.0024634905305665881,
-0.0012351410708309404,
0.0049007650979965914,
0.0023611284081757576,
-0.0021970154594387627,
0.004935068277672189,
-0.0063263739849675864,
0.0060061350893923305,
0.0082476850048181383,
-0.003361816058110729,
-0.01141638460214011,
0.0068204954984932079,
0.0028521165749675094,
0.0045431440745598737,
-0.00098848281976751922,
0.0068427769833817468,
-0.0022482867104451146,
0.0062239797344971698,
0.0094789380493402742,
0.00015084131962492578,
-0.011099257668115004,
-0.0041632526270823965,
-0.0067838339874010086,
-0.0035436397042945163,
-0.029620803973375746,
0.012370931621211424,
-0.0086610983872571316,
-0.0052925762239418262,
-0.00087419564581866192,
0.013018314895406507,
0.0036822479181460449,
0.011581372744475552,
-0.016928016273373255,
0.012489305724168585,
-0.0039474979910512319,
0.0070037768475702273,
-0.015127901804840853,
0.0055555282202934316,
0.0045475529683202138,
-0.0066455462326775201,
-0.011431744288592482,
0.00052807542947678782,
0.00031835722192081247,
0.0039884150113275651,
-0.00043715137127108922,
-0.0042942494542952897,
0.024240598125893662,
-0.0076603114386200877,
-0.0055027420789116885,
-0.01626140572020349,
-0.0077642965533419143,
-0.011641090915932921,
-5.2562984558397642e-05,
-0.00056154954273443178,
0.0018841045953828348,
0.0030116122262124284,
0.0031052443443219105,
0.00016393036054749042,
-0.0034814008707055293,
0.0044239996585296757,
-0.020960400871470233,
-0.0032132258211958835,
0.0031826791790394073,
0.0026070354921626081,
0.0045557410303560643,
-0.0029166817840116537,
0.0053285979618224281,
0.0026131374993632189,
0.0053499185835229075,
0.0060075039262366898,
-0.011415322142107638,
-0.0025112580203805893,
0.0041487162364709619,
0.0037616941954958581,
0.0075453023578764458,
0.0011025361807788555,
0.0093818101029493183,
-0.0019656242811569749,
-0.0039322031163222266,
-0.0085087628711359147,
0.0090668761557530855,
-0.0038125490245524644,
0.0049942210142614671,
-0.0020770953034488495,
0.0047058327914136005,
-0.0024503750813791849,
-0.013823699713744577,
-0.012684347126180492,
-0.015947719267119059,
-0.0031690699059978324,
0.002721611500953086,
0.0087566012370010084,
0.00423493294694421,
-0.0040422648448952677,
-0.00016092954938699017,
0.0020654745761578427,
-0.00010600892724676831,
-0.010649588160197893,
0.0014021463024073142,
0.00015263084499140259,
-0.0045765687137351877,
-8.0116886339549678e-05,
-0.0047074222779886904,
-0.0035887306528090222,
-0.00033476102426162693,
0.0089236743224135103,
0.016378506703456912,
0.0058452788114168918,
0.00054292336010398749,
0.0097617981642461049,
-0.0048837338784976795,
3.7564749390725826e-05,
-0.0047527850353699299,
-0.0021828243158948705,
0.0027351750275404069,
0.012785439130488276,
0.0027017041492771138,
-0.0095929694115529339,
-0.0037419859599774653,
-0.0039390075584843521,
-0.0097505419780868543,
-0.0097183055846549252,
0.0040559276025918314,
-0.006557707544395542,
0.0010201293681961433,
-0.0011081548111527212,
-0.00071009272352249393,
0.0023548911259617744,
0.00052060625682027073,
-0.013345279558361647,
0.0034831483064493049,
0.0044757173302876979,
-0.00054088940788737092,
-0.0019285544418950874,
0.0036092544542375244,
0.01202284355128103,
0.0013913377250168567,
-0.0023079998382486639,
-0.0013087215642022755,
-0.0031946869649822369,
-0.0062999065646001792,
0.00053155827200583789,
0.0062425593484940825,
0.0080764783329581261,
0.0030091380059070086,
-0.010389259351272587,
0.55758881419766548,
0.21678755796922949,
-0.13289125199017912,
-0.086492846983710334,
0.14459380501849009,
-0.011994706311586154,
0.012248518129022178,
0.069997903957234042,
0.10887914524834766,
0.077584926601450915,
-0.25241591389076956,
0.09523606959637522,
0.17661596707041638,
0.053772648444602479,
-0.14687900141111171,
0.62555153950086173,
-0.016006851759155928,
0.09825996674292202,
-0.024992068592445696,
-0.029157542055117759,
-0.028393623707850667,
-0.041417669458420681,
-0.095942888500626794,
0.074377756349663302,
-0.14058536903058308,
0.22292774751387362,
0.3555896003768878,
0.0075181860037847777,
0.095868254459627683,
0.14212575141334347,
0.67452038170303164,
0.071823190285314184,
-0.16604323246226099,
-0.0036822303873922939,
-0.07684980905988209,
-0.060902128282783623,
0.0046866891088271729,
0.0034505383107610809,
-0.12162892121229743,
0.17753701693915311,
-0.036253696733606879,
0.0048201028905548995,
0.085403963147902773,
0.13374793113933667,
0.039737172013068214,
0.53805019700353718,
0.17785787742214185,
-0.05929682870888435,
0.027957470741647679,
0.090973184503944038,
0.054250332189693856,
-0.015475211539979801,
-0.23706540399701534,
0.03575286319176639,
0.13171502447324254,
-0.085271426765059985,
0.048775084204243056,
-0.15947845990233528,
0.18891419586036542,
0.061427940879593593,
0.54444122919482707,
-0.0070335406610792925,
-0.039358265251444334,
0.059392722085291103,
-0.028865360440981425,
-0.16368781054160622,
0.1775481225858159,
-0.18308646696211506,
0.046906591951864654,
-0.018799932563926716,
0.22116912703344555,
0.21478507696955224,
0.5623730471682622,
0.087587914621829702,
0.12351168614736104,
0.43381909256179851,
-0.0032541334982366826,
0.11024367022515862,
-0.045480587993609052,
-0.2764104497490586,
-0.055231259915403959,
-0.034569939188126626,
0.47727200576694501,
-0.21166517647127583,
-0.088205492180023576,
0.26404277716120722,
0.1442087487183725,
0.3330412781070885,
-0.15117013352646724,
0.15771377904954906,
0.31379207209879717,
-0.062155461859467943,
-0.027666980777838721,
0.15524878597353389,
-0.14039896638630298,
0.13816623356901608,
0.073079648638076283,
0.22951736022573593,
0.076118506462128227,
0.10760613284534193,
-0.10489922019481518,
0.12286343414838172,
-0.012283083259648038,
-0.062655422890020102,
0.043429851676105677,
0.56370564553555458,
0.014425069113878789,
0.074709459424109517,
0.0011251648113636081,
0.044307159133548935,
0.217772960311264,
-0.11122520646683015,
-0.041633414303270395,
0.083602322662058456,
0.12316866639862926,
-0.070490388206954982,
-0.049632592618606308,
-0.024009013446038618,
-0.021601174983402194,
-0.094322434063834198,
0.47783635797874968,
-0.055135522787059729,
0.10291435678268716,
0.03250021485698773,
-0.18373374304179721,
0.0099788091036992991,
-0.062888301261875196,
-0.20719675975697791,
0.089530187597573085,
0.031967295915882266,
-0.12545864464606904,
-0.023438867258146309,
-0.022919677387221195,
-0.014301044917978629,
0.045809881493996514,
0.64010943308054791,
0.19202712901593391,
0.054404731606534605,
-0.12029013782482068,
-0.032125991485905968,
-0.15581014449459349,
-0.12588397065918328,
0.1926891363514458,
0.66631905532737812,
0.0077169046545939495,
-0.0045997223250784586,
-0.010704292896089753,
-0.033415699733458579,
-0.11095915702087739,
-0.022200395334643408,
0.71441612217540029,
-0.0062078692814037575,
0.34814339412447093,
0.039407414023900619,
-0.016609699194150819,
-0.021520345639412537,
-0.066458579753951863,
-0.00647201821754558,
0.041210434932340292,
-0.012287398140648295,
0.1088840310524197,
-0.085073935847565535,
0.0032921403710829979,
0.01234240883148457,
-0.018152651833506457,
0.56047620216994865,
0.14341485576886523,
-0.03260502856229669,
-0.0035181101764838961,
-0.14385911619984934,
0.0084551118712933443,
0.13717764593362505,
-0.0036363864322918123,
0.031138251476573047,
-0.01805167281091603,
0.028892723174695687,
-0.021530854453132992,
-0.0076573392724035129,
0.071673165126000943,
0.088920017667115811,
0.61298535229259754,
0.045114605079870272,
-0.016463335390284436,
0.20451244010524625,
-0.31755344313488482,
0.15258828598820742,
0.11443697785004911,
-0.0056644357081396526,
-0.044742651996499017,
-0.058594815513813708,
-0.029268506309501667,
0.14859380131658642,
-0.095541775866854445,
-0.03149301764483281,
0.20474114073590269,
0.64399247213042576,
-0.067795085679119529,
-0.14548865520858906,
0.026154963024214644,
-0.012521211902357244,
-0.059299255881640346,
0.056738978154499048,
-0.044311554151489109,
0.030500619002103223,
0.023962629604402368,
-0.029409178218235278,
0.053504874194109757,
-0.26178242461609619,
0.22072691831178126,
0.082931477474207801,
-0.080597433293640205,
0.083959472102044783,
-0.015937758872333667,
-0.071185305863568124,
-0.080776009331625431,
0.03615593727866117,
0.037196189115726128,
0.033488251554997843,
-0.060217135709751374,
-0.061642948576563376,
0.063496195434063415,
-0.058425960179343157,
-0.063663219695212589,
-0.045260464795644537,
0.0081804664249943079,
-0.00088867697106122755,
-0.056423419431019951,
0.0081598969628142864,
-0.01111706762271851,
0.0099175938719455944,
0.0073591117346102301,
-0.020001471071183431,
-0.0068961754087984422,
0.0052856856805900731,
-0.0029767626900388945,
-0.034782230600453191,
0.013301905649562013,
-0.0094816130407188413,
-0.27702055742010168,
-0.0032848409947843506,
-0.30125807535949978,
-0.063334698227645481,
0.71989245363111698,
-0.440420496224392,
0.14497211955384592,
-0.074768079943337562,
-0.35672992286258343,
0.48009928379928918,
0.11465041861514075,
-0.29269753765569156,
-0.97265892644648144,
-0.25326489749764758,
0.0096472651840802878,
0.009417493478456853,
-0.013907350994748114,
-0.022365041005008184,
-0.014675309420899195,
0.0046378421411085871,
0.0040037686402942555,
-0.040413382476327676,
-0.027785470493052227,
0.0081774186242367999,
-0.0011001422796519829,
-0.012050764755594578,
-0.01246193976799209,
-0.002295582553250566,
0.034781947652803867,
0.0059929351406214412,
0.037519630001459615,
-0.013342650777372001,
0.058596473997642347,
-0.04085025991144127,
0.027223549958033607,
0.0082792745023507162,
-0.016398296618419871,
-0.030575777535524797,
0.0087471672597353532,
-0.0088845710706383953,
0.043742325437798629,
-0.062010122863758281,
-0.016293850380283043,
0.0030286233218453609,
0.028804437462483606,
0.0070752281737606025,
0.018851756987426804,
0.010461931965563782,
-0.0048295719559029405,
0.037014833020474106,
0.0075785374211950959,
-0.0064100141940250394,
0.0026293277325034285,
0.017696990784528143,
-0.0022518251057458923,
-0.0030649575182453009,
0.24259367212317165,
1.3214125945775554,
-0.42732436335068419,
-1.224504832174466,
0.52001904155779766,
-0.56284300075080373,
0.46465894133105295,
0.052796603459161436,
0.065429321484416172,
-0.080285253702251771,
-1.3770925162241314,
0.56297226544286261,
1.0149344424797471,
-0.4883399429926279,
-0.1311385493438216,
-0.28067950793598834,
-0.17997580679599393,
-0.22840181907994922,
-0.055000087446368223,
0.16765659900133079,
0.1079886228042737,
0.10936759791033196,
0.0033642830099823249,
0.12075989958355687,
-0.22083153463115315,
0.088166425293190187,
0.025547473392506626,
-0.2124157155792544,
-0.24772724165437823,
-0.016003531777755597,
-0.42492195678532352,
-0.095829523648350928,
0.78091442842840775,
-0.42152602591669808,
0.18618252617999331,
-0.11296047283030519,
-0.33092425787906393,
0.46293790164311249,
0.0802506094207069,
-0.27929016163771098,
-0.98746137564078773,
-0.26165871911381977,
-0.10573354466618631,
-0.21908534492608828,
-0.10153393979778896,
-0.0033288481230738906,
-0.054248504162473406,
0.0088757041555788639,
0.001958704749982533,
0.011003881967830351,
-0.10975361540318604,
0.046220578777742924,
0.12753375680602502,
0.030611831024924138,
-0.091324919546783012,
-0.023355314496133171,
-0.063750535041749282,
-0.092732213697974714,
0.13543567727641151,
0.071234953130855136,
-0.021039861025995431,
-0.06533170953048964,
-0.060566845491215125,
-0.0090549496209602759,
0.10091047483562982,
-0.034226237730034456,
-0.043044356517325466,
0.12036059009678342,
0.11880692518791233,
-0.036921137587916229,
-0.049011248824993067,
0.07436446192182522,
-0.0074046520853486668,
-0.050771758337499855,
0.04136786074997377,
0.01041312227235448,
0.029430686362441581,
0.078431422322670488,
-0.032014267893083918,
-0.030910871436217915,
-0.13506363765663709,
-0.0050015025860468279,
-0.12990914083860933,
-0.12351310903653558,
0.051154884762745316,
0.10659159615358814,
-0.18741645058924469,
-0.2664563318099003,
-0.0037062454817462383,
-0.014618598014007972,
-0.047513025394708044,
0.010781931046533881,
-0.0035667975092379357,
0.112486638009324,
-0.20473012305301419,
0.021951407274970559,
0.046032886225754924,
-0.091804963904079911,
-0.13536830359950178,
-0.11897629824476141,
0.17530524915396312,
0.13177928081152585,
-0.25935896355206844,
0.057722802664258048,
-0.025428363137697797,
-0.086491780722805695,
0.012002528262889837,
0.017698460020353898,
0.16494829107407735,
-0.14443560656126828,
-0.17563839035361356,
0.065870510941196669,
-0.080103727342156567,
-0.20678772924179334,
0.15416038869292772,
0.28812145936115446,
-0.28157679052235018,
0.16005959908380993,
-0.11207011760603089,
0.048075629667854718,
-0.08552470951893916,
0.26080931297915744,
0.36552231306270178,
-0.043776430271578834,
-0.20575334578991003,
0.22891530314831254,
0.18983548368618358,
0.39451473005288373,
0.028526392135077815,
0.052760595881681277,
0.094998382447558108,
0.053475128106077317,
0.022762838701557746,
0.18517440000277141,
-0.19567119695425697,
0.16278683774973599,
-0.3153005874656255,
0.097902414604848276,
0.2610220609697636,
-0.11187082844084416,
0.025582841253775603,
-0.26475341980679951,
-0.18360363117800782,
-0.14020252680024178,
0.0050307462954265209,
0.077419039085692531,
0.038261672294893967,
0.11225611086466637,
-0.073929633532242189,
0.062778607217307936,
-0.1623584658543305,
-0.30390901430467904,
-0.25910095969545399,
-0.081470416664411932,
0.072255201185978307,
-0.17637526115127206,
-0.17570894226727699,
-0.46683717396385049,
0.051092104408599376,
-0.21648909061812951,
-0.009592198849330158,
-0.28407595461341811,
0.06474504387210743,
-0.19680197161673765,
0.048249522265098051,
0.0065810345299404287,
-0.23254444877988939,
0.087157893873799339,
0.010527543272664535,
0.060126580393084182,
-0.16346279104456565,
-0.060569254141625818,
-0.046609722986007136,
0.12396012089805264,
-0.063281064165478948,
0.011570078133608054,
-0.073116850462932939,
-0.041720760757975303,
-0.26874856805967057,
-0.20102574631161349,
0.010417246331534376,
-0.13742340452520593,
-0.12162928274479851,
0.017286248309639665,
-0.023605804408231245,
-0.1336876575178953,
0.034456272980752975,
-0.098111441911794731,
-0.11642668713672667,
0.018803611844378759,
0.067114926042365491,
-0.07379848884992013,
-0.12774612384531828,
-0.058500897196613742,
0.19276573440600386,
0.037322086611095033,
-0.095436327796768264,
-0.14453067001587086,
-0.10767527781754072,
-0.12500351432966827,
0.0034773745733844654,
-0.024196740572110902,
-0.052501220151647106,
-0.007065299851604161,
0.072032095350588188,
-0.055033979108774993,
0.1082628909056377,
-0.26136090327679129,
-0.068511604124167333,
0.026452617721942025,
0.074217521365392614,
-0.075155872088261161,
-0.00019947020949319096,
0.078025023822760539,
-0.07324664712086186,
-0.0031220856025557697,
-0.028948337342854073,
0.02957443363326388,
0.0033592048507809402,
0.073274055745879113,
0.11018869222775224,
0.010167548834009995,
-0.088981220141346878,
0.037215838181813322,
-0.12151310293454215,
-0.0032050103289206822,
-0.074124891154307773,
-0.33162516639269496,
0.18194412311072505,
-0.16581394917101008,
0.078394185080146325,
-0.10745930011050103,
0.14670560223129483,
-0.23527049469408248,
0.0060865186031576158,
0.030094885915511113,
-0.13227728974473435,
-0.17507841025403262,
-0.0068535929012985344,
-0.011235137731588022,
-0.008041711091195709,
-0.010122801999309901,
-0.00073546562030760122,
0.0039222988348106792,
0.0073778535020793462,
-0.013154715607788156,
0.00069292498922120889,
-0.0017649804872153906,
-0.0067841619617557422,
-0.0049060060674160086,
-0.011013232434961821,
0.011647891176198154,
0.00024171406898052731,
-0.009342859105415666,
-0.0019392586202433882,
-0.0019996021496929664,
0.0020094128002201002,
4.6355606833188062e-06,
0.0010811294889442511,
-0.0035218338505679627,
-0.0055747992236683036,
0.0053214527877660771,
0.0055386336430396218,
0.0045062207951642209,
0.0055092179979236528,
0.0014592267866220439,
-0.0061204553164280464,
0.0049704066960854897,
0.004565294432392869,
0.0010632718442909663,
-0.0035113257576622823,
-0.005562391744423135,
-0.0006980626040346353,
0.013027626098165672,
0.00075654168085068248,
0.0023045823309722048,
0.0063571724202735975,
0.01302063632165476,
0.0052983780345006067,
-0.017558174241651188,
0.0027585007151827733,
-0.0084118563734024362,
-0.0030891561042793356,
0.0047938217598170697,
-0.00036895012301406101,
0.0042390106133211878,
0.00080940288448970975,
-0.0098477999890476918,
-0.0030802997796522888,
-0.0035496787344918394,
0.0026626652052956371,
-0.0024526177022677364,
-0.0075502693729911485,
0.012871442441308915,
-0.0056210432175192908,
0.0094014266422603101,
0.0037777315766701985,
0.00012562797635079308,
-0.0091504408982470576,
0.0061197488778873734,
0.0027134739693898862,
0.0061804556917494022,
0.00020968514398891946,
0.0058508097277693294,
-0.0064657840792086852,
0.010353053721766238,
0.012271971832225717,
-0.0016534033699059827,
-0.011153234388370624,
0.001679671032208119,
-0.0090454550932522106,
-0.0030754085009268334,
-0.020922684711287352,
0.010362126867353962,
-0.004282246637389373,
-0.003323309577721755,
0.0019246132218270378,
0.012516271037461777,
-0.0105200308389705,
0.016774620993074293,
-0.008203251489108155,
0.02624859587640933,
0.0084501310290910365,
0.012751972852788151,
-0.018977905573869022,
-0.027752636027247663,
0.023182908065475304,
-0.0097135222167336402,
-0.0083173727649844716,
-0.0074705908155879496,
0.0030313412405576427,
0.0012679765236048969,
-0.021155842822728088,
0.007311097494021028,
0.0041105334432900917,
-0.01958977141101954,
-0.0067500983969670299,
0.0032354395109407776,
-0.011420920319445941,
-0.022187712215830466,
0.0075130209080388763,
-0.0016280911151804339,
0.00065641791849155914,
-8.9968125254088002e-05,
0.0025017439135988691,
-0.0050929231023037176,
-0.019302651266867542,
0.0084706043956186694,
-0.017908977757745911,
-0.0076006757911504562,
0.0070552971048391845,
0.0016150510424777415,
0.0079864800596119549,
0.0028254863673248093,
-0.0014634340234815717,
0.006615872856512172,
0.0083563081214333597,
0.011311160504695062,
-0.013510993906950571,
-0.0029452960212522591,
-0.017388588944167865,
0.0058324769369989997,
0.0043360406431131497,
0.0043241634274079881,
0.0081832898775784819,
-0.0046110745845773125,
-0.00561821875745077,
-0.017006165813129335,
0.010103837276420603,
-0.0037448301476985979,
0.0071273310875809293,
-0.0056360839617498465,
0.0037591213964766868,
0.00011704680574349753,
-0.010503613217395985,
-0.0097084941259741025,
-0.013357409586160688,
-0.0065354318066111325,
0.0047697956298637378,
0.0061494585980959842,
0.0073348001556050244,
0.00099186614791857354,
-0.0023047441047845782,
0.0038564949176513458,
0.0010332768867918898,
-0.0075751355138991162,
0.0023719281561553405,
4.4575614583927694e-05,
-0.0076399573536209192,
-0.00016859208409143652,
-0.0073632389855638322,
-0.0028420869468864466,
-0.0036037500083548968,
0.0042155136691544373,
0.0133115649023361,
0.0099075438517534763,
-0.0022693098237632284,
0.0076461870074877375,
-0.0059593977745914881,
0.00049795830215980396,
-0.0036502808022212431,
-0.0041913259207528282,
-0.0020595795521094013,
0.0050878452969112583,
0.0073831579041939571,
-0.0010703399989239991,
0.0028688319813265678,
0.0028560169382244021,
-0.0046519393253525009,
-0.0083029202464429252,
0.0047364849503413508,
-0.003132303740816311,
0.0019077976392220123,
0.00020482788006679961,
-0.001927153376969444,
-0.005407258667234782,
-0.0095087146996182485,
-0.003043177740880722,
-0.002285937194473443,
0.0037377531727314172,
-0.0009544799429456784,
-0.0022546421641555865,
0.0052899915765119172,
0.0077701817192757441,
-0.0014547004095435156,
-0.00021400766657116391,
-0.00057498821288071947,
-0.0016339575686182164,
-0.0080568456394950125,
-0.004154402532938346,
0.00074238202116202144,
0.0095259362752046287,
-0.0023011930018201287,
-0.013489742215220661,
0.66499637720895033,
0.12956924408645082,
-0.054299132142910621,
-0.140970644027678,
0.10687662065602412,
0.016453423883333491,
0.019742215525976589,
0.035232982600387194,
0.068723077597284563,
0.080501115209229937,
-0.22472898862532734,
-0.057322051262507334,
-0.055707242309344762,
-0.018785508628263399,
-0.062237627398198964,
0.65633440751240413,
0.059858314523987946,
0.26811999096460848,
0.041545819341607837,
-0.093757948097789187,
0.0068308572804072027,
-0.015032262826655839,
-0.10920796031871861,
0.013473938165194061,
0.0091867337650656088,
0.14810262636488208,
0.49390190155937824,
-0.1013295218177418,
0.070858928400073573,
-0.06289155267981951,
0.69243847886449705,
0.22077114549968407,
-0.17457331831684919,
-0.054778415029179989,
-0.033566304378291507,
-0.072760264413718412,
0.03183032867565791,
0.0001495329936717234,
0.036657901217992707,
0.1043644390710633,
0.015017332297591468,
0.12871540517812058,
0.028452056569503129,
0.17915286425040169,
-0.073000064021122787,
0.54858413815074647,
0.12963927296385555,
0.017483232872274865,
-0.00022203308520100549,
0.060076599048032114,
0.042188964293882525,
0.029784504778752895,
-0.27515462470111507,
0.092644088416886428,
0.2360023206895259,
-0.050989867382841843,
0.14372267322472704,
-0.12438468421324107,
0.28985322053676815,
0.18028862028655299,
0.60742777271157988,
-0.021705681890003197,
-0.0059964821093384793,
0.083238876708133874,
-0.083329734194022523,
-0.12398858427863081,
0.26436647997007695,
-0.12788835374197344,
0.13032353893418691,
-0.049327872798043619,
0.2616206405978922,
0.22495303231707264,
0.24026568799089212,
-0.31761886798306288,
0.096914838852124457,
0.45132841683834324,
0.01978833419021378,
0.06387757911800826,
-0.042045666109363729,
-0.20951164622239857,
-0.26625705712680575,
-0.077302942428023075,
0.15763906679292441,
-0.21343789842853583,
0.0078803720867160563,
0.10914974373399962,
0.044873348907331266,
0.36983309087276844,
-0.090069918086541134,
0.11821244087992286,
0.53266733230866659,
-0.0067235585195009814,
-0.10327478780062094,
0.061403442100571817,
-0.077275285362727056,
-0.020007722726312072,
-0.085758421180466948,
-0.048926015764528201,
0.11867826058461237,
-0.0011389831378986765,
0.027236170804507794,
0.29918887208021461,
-0.070911491557585193,
-0.028593490736944602,
0.02121606082200158,
0.66803539705625503,
-0.036280656311546887,
0.14498898125961035,
0.07313874544720407,
0.079436077002404251,
0.1706721137475514,
0.02411778866133454,
-0.098930893059899924,
-0.13413460653631695,
0.23158150153347046,
-0.22341200757938964,
0.061435644863858718,
-0.051620664254457133,
-0.051604506309873024,
-0.21060926314859091,
0.53863940818375,
-0.21563295972937677,
0.30316014159739957,
-0.041303872791700579,
-0.30477254492089223,
-0.027063965387277133,
0.075585917117911933,
-0.31852213571544435,
0.15986039071480618,
0.24753239073179734,
-0.09755202952659596,
0.014936561702011734,
0.033872300475090676,
0.065077184805116386,
-0.0094005190333169737,
0.64556801612169346,
0.25660055741391496,
-0.041507627263381836,
-0.20882040882983907,
-0.054656600192045136,
-0.067050867014294399,
-0.14401158070417658,
0.22283324081645228,
0.42926217724612253,
0.060696441081744316,
-0.13066900973817008,
0.031594336698947643,
-0.1034838038472639,
-0.098888740437559464,
-0.096308801333029131,
0.76596962806244984,
-0.12635937660273633,
0.037595930321749592,
-0.12306305250322136,
-0.0037897192596575359,
0.11170538610129094,
0.026003401945465607,
-0.14674536261150203,
0.088691976182147178,
-0.023802695217999076,
0.083859924124200916,
-0.16024060602768606,
-0.0047106210290384599,
0.033482502688434786,
-0.017404916998022858,
0.76268619517944769,
0.13892611473445809,
-0.10411543255730499,
-0.032361295385375646,
-0.32819788769159541,
0.023490828680140876,
0.18521679183827158,
-0.069048492357981425,
-0.012889157361931681,
0.0030841503168436246,
0.035172409789229135,
-0.013617836448302095,
0.037098447158478862,
0.24044802883180064,
-0.14848095551178325,
0.58660000722842376,
0.016566750176140878,
-0.14472469007641467,
0.1978865079034971,
-0.28936817515020591,
0.065819606276116119,
0.086904845104290668,
-0.03484504356149714,
-0.034107528944994782,
-0.12014263259338707,
0.022953753918003073,
0.16595729643820428,
-0.072360278400416395,
-0.0033902931300893715,
0.21044836369470576,
0.7686486773436163,
0.10331579433948782,
0.084271713320212355,
0.12421564106459045,
-0.12202377212194507,
0.095698263041019624,
0.058406795811216286,
-0.042613537732072451,
-0.047624402600238425,
0.00077941352952742024,
-0.10777066421419479,
0.085752142493963443,
-0.14436389629770441,
0.12630533482089118,
-0.20063863089320891,
-0.086399175598841305,
0.0070593220655870174,
0.084021811886121067,
-0.067611685146153316,
0.11167454293601982,
0.0060125403375087191,
-0.0021186488571193979,
-0.05008644878805802,
-0.016371046143398432,
-0.10545274048751073,
0.11236909507965993,
-0.019672964927439689,
-0.08899637678233302,
-0.017585628427070205,
-0.0044165448817963388,
0.008005324356222877,
-0.028322724859290133,
0.0089390537961321938,
-0.012534475940221723,
0.012288280388904895,
-0.00047817457103582837,
-0.012105136899339593,
0.00093242064879293192,
0.015226205947539859,
-0.01946779826653388,
-0.0090803053672336067,
0.018749690756073911,
0.020868147162090695,
-0.09499128563774753,
0.44325298570713956,
-0.83486982956812983,
-0.0061633819426195361,
0.82108230798542214,
-0.73581990683524734,
0.43630026423647422,
0.14535268056244843,
-0.62433638080643994,
0.73444521403950902,
-0.22412987611690502,
-0.42891015826066414,
-0.77288092743127101,
-0.25696835490279263,
0.013861807888588333,
-0.016142740454875799,
-0.03245422117930663,
-0.010222958383313243,
-0.022482790209946875,
-0.0020967667316807896,
0.0043955290467436259,
-0.051426465833542059,
-0.024213241783695008,
0.011405645339867748,
0.024479299702395124,
-0.030372109070905203,
-0.03675827415192711,
0.0041637366730344766,
0.036790198764037448,
0.013291855428990713,
0.032332413009855857,
-0.022218701419895324,
0.07176610036627408,
-0.034725007301254079,
0.0254480663512794,
0.0034446934128696573,
-0.014852003002032569,
-0.038253192813084216,
0.010053980195808072,
0.0011011827796701431,
0.015525711849676927,
-0.045409227974659468,
-0.021667007666121178,
0.0013400522541764477,
0.029003667128221257,
-0.0011885338292169662,
0.01517640619224608,
0.0079264262193877236,
-0.0057456769494565723,
0.038983306015191503,
0.0079129705611614108,
-0.02142099654383944,
-0.0035109732553024985,
0.017804766125223782,
0.0010904316710978633,
-0.0003442454424634092,
0.12935383543975282,
0.85048010774916483,
0.054986129218425557,
-0.90274132270900709,
0.460517345104344,
-0.62152159973419896,
0.31714545548079931,
0.085299856388661999,
0.06040252756219755,
0.0091140100296494327,
-0.80552614504044417,
0.42443828525715521,
0.79689657028927485,
-0.28248423795677163,
-0.1835929612513178,
-0.60838753597412998,
0.26575828036574928,
-0.17762667638948856,
0.056965166045646394,
0.16459752876521852,
0.22934954503225724,
-0.007749025776264332,
-0.034941291337026427,
0.033529216528457972,
-0.1358942834189171,
0.12300336542103908,
0.17146314148977154,
-0.3323986531770281,
-0.046514464000086998,
0.47207272815540335,
-0.9580656789645039,
-0.033862305506504473,
0.87565139658343505,
-0.72610371549792585,
0.47844500162666981,
0.12637156539113534,
-0.62962141919871117,
0.73574631367437193,
-0.26330710437572546,
-0.42344814723962854,
-0.77976531167679852,
-0.28543245606361983,
-0.07144077222383266,
-0.14755525238127357,
0.027575712226921054,
0.091814912146139488,
-0.0087408546712646057,
0.071631701273610349,
0.059620940660705869,
-0.05318006239771856,
-0.064512575890119411,
-0.039421077077372947,
0.069669849422714827,
0.1394020250530478,
-0.047027815269917769,
-0.042278950244244676,
-0.14030378049346232,
-0.23078142073256183,
-0.23483895306160793,
0.0086884985156303954,
-0.070908129408640747,
-0.077882639981577947,
-0.13692220402644048,
-0.16984931384524216,
0.15743267296092997,
0.0030536930303935641,
-0.040238793897411938,
-0.098654421292192068,
-0.076497445281809198,
-0.14790152587967884,
-0.13884426321151919,
0.036188823665968844,
-0.064098760857616274,
-0.05917356026382093,
0.053711795366597072,
0.0018920216951388816,
0.0039183260177459494,
-0.057941506670819654,
-0.0067253649218892708,
-0.1119819350005149,
-0.086580464754706821,
-0.05106079496109224,
-0.18479783246841469,
-0.1219235601722426,
0.11400602353648889,
0.058818442787387654,
-0.1198383432356971,
-0.1888593755442016,
-0.036647588914860772,
-0.01515363277823531,
-0.019646775085253285,
0.029832097214880528,
0.0029317838347311265,
0.065175894393801989,
-0.2471239250568717,
0.056718237778370047,
0.088126997905842677,
-0.083906846989551545,
-0.2162613738676816,
-0.056819342640218908,
-0.11239421446612143,
-0.020898751479711045,
-0.13846938808078441,
0.054028564075957228,
-0.13614750173058676,
-0.22739372327121884,
0.037583651089789546,
0.032758269612769932,
0.13483668408527469,
-0.11392715245363565,
-0.40817240853513115,
0.0011897652423378034,
-0.079483472012848499,
-0.22446564245412959,
-0.0059665019824486874,
0.24893897135234391,
-0.20062106380210556,
0.19537946676002965,
-0.096640399147751466,
-0.030188712434522497,
0.014122041755171134,
0.16553108605156344,
0.16757440647878796,
-0.010452715550695884,
-0.3157708211717139,
0.31097131107614051,
0.2084148071014659,
0.38559843452043607,
0.21644144932607298,
0.10851360719902371,
0.092828273761175514,
0.052603888995791416,
0.027578819335008806,
0.045151679365898929,
-0.092356279455684961,
-0.12546464031306595,
-0.27734246281143476,
0.099280380303929286,
0.19326053915867056,
0.020748692979150614,
-0.052911365309953551,
-0.19542314800699145,
-0.08192790778980015,
-0.27442717400723393,
-0.012929735740828801,
0.16015892832640433,
0.025870147858379475,
0.044146793561937965,
-0.021751970619189091,
-0.051952390551980102,
-0.13376394514227788,
-0.10022307524044102,
-0.12451315090863917,
0.028896841481445227,
0.12347451883564764,
0.0052077048577422813,
-0.42202239079841303,
-0.34278678578169641,
0.10030818071886731,
-0.35143275744753161,
-0.043491023185775267,
-0.05776298115890862,
-0.038524953171399784,
0.03173571514365936,
-0.10851691320874825,
0.041785471524113563,
-0.16676538919191436,
0.091235871896676465,
-0.030324273457766598,
-0.034622156396945075,
-0.06639338229646316,
-0.020645333598190742,
-0.10429392046989946,
0.091103417503690096,
-0.016301181920969222,
0.024229046449481133,
0.010503063686778129,
-0.03938914242495397,
-0.1117870397482281,
-0.091338500134701656,
-0.050859642545919403,
-0.049074912249719542,
-0.25479387021443839,
-0.17123980567130345,
-0.36254854863870928,
-0.2977160592068881,
-0.01755576575238359,
0.0022364857516936651,
-0.16246898123965001,
-0.062865607880858793,
0.096848720638741809,
0.13161062466253129,
-0.075295665045597329,
-0.21421053153178843,
-0.030716804768572924,
-0.027039614099140519,
-0.057326838009730367,
-0.060934731225405936,
-0.14916717406109201,
-0.20813933564634524,
0.10157769704151065,
-0.0037168546444302526,
-0.057332971295643007,
0.015777037783521942,
0.074173465588972365,
-0.031765237655736744,
-0.039358426127092803,
-0.19471309992848357,
-0.06624187555612987,
0.00027381832732226239,
0.029548807967854127,
-0.24325795586370605,
0.014213931145990294,
0.0018220953291683698,
-0.15949420161057978,
0.00011165485126992299,
-0.015088279511461385,
-0.0099703656458604451,
0.0023352202569810031,
0.088932366810529725,
0.24885591751901615,
-0.069625371436329977,
-0.18245983504893523,
0.017779863849441826,
-0.032137752981235425,
0.082416342703822143,
-0.025498287291385785,
-0.1230726228833442,
0.33457906264344445,
-0.11571835405032278,
0.10893052620626777,
-0.087321463291529969,
0.091188606156034455,
-0.17220473953324519,
-0.22086467933743956,
-0.067307579190248254,
-0.018803080193441048,
-0.30511103208365858,
-0.0022927996709658726,
-0.0073363602497970269,
-0.010580043632371142,
0.0056493813099950472,
-0.0059652397255134338,
0.00431284039844353,
0.0042364796576577629,
0.00030164529280454007,
-0.0034215196168961739,
0.00027607232695264268,
-0.0095660636321816695,
-0.0089396051937701178,
-0.0013419642826064794,
0.011038470476326088,
0.00063695238826076261,
-0.0052259988775137638,
0.0021350720854012716,
-0.0075439835239400977,
0.0017636818293908186,
0.00057439561012953338,
0.00054425491290309273,
-0.0045116739187022565,
-0.0083684912764350316,
0.0014812668802915078,
0.0012564549154693422,
0.005150820385164079,
0.0055566053563877588,
0.0013875206956383954,
-0.0020255690925799702,
-0.0062708465830318477,
0.00799519436035615,
-0.00086304180068137726,
0.00095571028550432507,
-0.007251670990708353,
0.0015081584239922095,
0.0074244314385641143,
0.0015569685947659784,
0.00033652901810259751,
0.0092144107247548283,
0.0034151734373176223,
-0.00095565787984592046,
-0.010410484707478549,
-0.0019031967308955346,
-0.0053819851760448945,
-0.0098701371052043185,
0.0042860725918053696,
-0.006098102824943147,
0.0051365358094288271,
-6.619602733469763e-05,
-0.007563941330842803,
-0.0018739620656487645,
-0.0022295766478211175,
0.0022880149607692533,
-0.0014218099012145958,
-0.0071484994154107275,
0.0072017531202119376,
-0.0055690550720396319,
0.0053480504878866729,
0.0072165533102995661,
-0.0065256912293660523,
-0.0090436131417403944,
0.0067242567060130723,
0.0036254599356147481,
0.0042843372280584029,
-0.0010149535575595166,
0.0015406235027215661,
-0.005484402645661083,
0.0053216853733607569,
0.0030751135139586885,
-0.00083086326861968296,
-0.018886988698545087,
0.0056908472650475158,
-0.016687771970976262,
-0.013305165819922785,
-0.032162890153767575,
0.010050044324114368,
-0.0057404164170533874,
0.0039392039350315223,
0.001863181096825924,
0.020290133557892744,
-0.011936890811281213,
0.010494838287426311,
0.0012936197117780987,
0.019888985458023898,
-0.0039837856239341206,
0.033419294683846787,
-0.020263964350062398,
-0.02933120320390304,
0.012053612897832291,
-0.0069859147766714261,
-0.010676907288404135,
-0.0039636482555822292,
0.0036029948039709098,
0.01026524788643143,
-0.019590499870571872,
0.015538381773279453,
0.0067280909413583142,
-0.0085347087391897756,
-0.0078279799383021154,
-0.012699271228642449,
-0.0012387643330813382,
-0.01292789966910335,
0.0086188984323784523,
-0.0034113812748625709,
-0.0022838662809001337,
0.00019811642369787404,
0.003146950872286192,
-0.0013895640606336416,
-0.0085392138018551157,
-0.002823700570491292,
-0.017057270236093228,
-0.0051745926524564461,
0.0013408277695956365,
0.0052062166406737316,
0.014790784123592729,
0.0027581006318480256,
-0.0056492127642563221,
0.011955731703525823,
0.0032360204540373442,
0.0085090422836122236,
-0.0093885462156393148,
-0.0034682382858831321,
0.0014744024118989794,
0.0039170329515872196,
0.0023708362694325274,
0.005997321326312071,
0.0078354744855894595,
-0.0058647133945661997,
-0.0033006446451698812,
-0.0035596365087485491,
0.0022979231356453477,
-0.0044661080013849953,
0.007178512210066137,
-0.0042252550731531396,
0.0021325166818463724,
-0.00084348594137896007,
-0.0096514869449344856,
-0.0071804453486073467,
-0.020674129230286251,
0.0016523069064578475,
0.007013607599695988,
0.013572319067643879,
0.0038548094844282586,
-0.00068939754907319925,
-0.0002245000868920675,
0.0039485970755147037,
0.0039763205400935187,
-0.0071444972531063584,
-0.00050060394953265548,
-0.0039089453076198918,
-0.016997625766407308,
0.0014260975745432726,
0.00054457726813386383,
-0.0020395913814310143,
-0.0036181273718997047,
0.010233001833374758,
0.011836528067818727,
0.0041239111111250658,
0.00053551338656314699,
0.0079113935805004143,
-0.0061144316934483153,
0.0013272123278927873,
-0.0042524943640334378,
-0.0054676554371386344,
-0.0023156245526252941,
0.0067266123548075252,
0.0086258245229791346,
-0.0078125494958586998,
0.00071117729316641368,
0.0001338338921139675,
-0.0095659596646599197,
-0.0018557774028394682,
0.0039545390066576466,
-0.004532999430750047,
0.0032260855217313587,
0.0013111623582932204,
-0.0014267527768307743,
-0.0019969523018325617,
-0.009209598521531099,
-0.009792153458525632,
0.0077603046548436307,
0.0019071482994615432,
0.0026618146508151212,
-0.00077122900878042041,
0.0041104619030216663,
0.010381663216277039,
0.0036731457939491582,
-0.004352502825913953,
-0.0005967424341187217,
0.0017349780068652582,
-0.0051816235872191464,
6.6989628523408411e-06,
0.0021862164242988412,
0.0085382622515393653,
0.0038709611615871369,
-0.010122070635071491,
0.65865123988536378,
0.13703717624385595,
-0.044010803316697197,
-0.11502929828258003,
0.082897842118006229,
0.025294596067193597,
0.035780946310584004,
0.056951514465874702,
0.11279755245731156,
0.084673975462560849,
-0.20020551412255508,
0.030721541856295512,
0.016837318902711694,
0.067286711290252557,
-0.082246010877274858,
0.61417185511421357,
-0.018635484039172465,
0.14389748591970222,
0.015688091546521617,
-0.042213611103014519,
-0.011992203292009368,
-0.061293915907084683,
-0.1145659542909024,
0.055890692882093418,
-0.038707527163488818,
0.10627111957622419,
0.45720157970447611,
-0.12230728757935204,
0.080924321629729692,
0.077557949226389616,
0.74506082159705656,
0.12342606661654298,
-0.12643709114006138,
-0.034604070720921892,
-0.074945888708369143,
-0.082293772950248062,
0.013626168390879077,
0.0082744592118537252,
-0.075293474119662654,
0.19235199470719333,
-0.001920226028399001,
0.031604944769776377,
0.019898133413480009,
0.18021138324643854,
0.036594923034643734,
0.63105476703563901,
0.12917851692099197,
-0.024772139365648514,
-0.0087913579199217304,
0.096886901739848152,
0.028438403279697003,
0.023222346404487948,
-0.2154445510543552,
0.08452150545540571,
0.33134094623753391,
-0.027317687331193326,
0.080729616878372379,
-0.099930123066666598,
0.22053206720982563,
0.10299860085913247,
0.6452933823477911,
0.058963055697466425,
-0.039663775274144636,
0.02991065499863637,
-0.057243204585128507,
-0.13145837107442176,
0.20418135811221358,
-0.15270696627825978,
0.22491789411696478,
-0.056660121367972119,
0.20600001215758837,
0.11492895562948285,
0.44757075371149752,
-0.21424054852535662,
0.10932370159261237,
0.47686058910953116,
0.048224194675233499,
0.095503987633688503,
-0.027640847246010403,
-0.26286123378203363,
-0.186433450278671,
-0.016419263838543308,
0.34915437523518361,
-0.23614039501366216,
0.023758663328499952,
-0.055400236720181781,
0.14627416661586867,
0.23893417182940616,
-0.11877180715595421,
0.085015439608607024,
0.45755611301753896,
-0.067707238261099617,
-0.056172948646775106,
0.11071559547357543,
-0.026617674630578129,
-0.029713485955097284,
-0.24343437238426391,
0.040229913282035575,
0.15372957348380936,
0.16719892057069927,
-0.011135666803644806,
0.34192059784649742,
-0.12034294038748104,
-0.051006044148118969,
0.074917288693525236,
0.67737590100529421,
0.0091681560029915534,
0.14769026735290613,
-0.01826899669207829,
0.12005651301925206,
0.20772877437605219,
0.012404871918511536,
-0.089654305214825744,
-0.064755534393672598,
-0.16784937220018917,
-0.22373441773855796,
0.1308243785068513,
-0.1494222919604673,
-0.0536300507482056,
-0.19577116532689839,
0.46922143371076125,
-0.043020551138547761,
0.18632401501199614,
-0.21750498088339804,
-0.29918689725099407,
-0.11168134429658252,
0.022629036118703288,
-0.21961046027853812,
0.09480461355093138,
0.1303705049756414,
-0.079176600795803312,
0.064106755581073427,
0.01319394130410774,
0.039046016247731664,
-0.011257705618136844,
0.63719507451194246,
0.19571367293818714,
0.008202061905238164,
-0.042629829873381084,
-0.036208359314250725,
-0.020003869996444146,
-0.16629003873275905,
0.14525325586131288,
0.50315032472295862,
0.041902456613897104,
-0.083036894164837907,
0.058340399211782037,
-0.08115825584285298,
-0.10974612546352359,
-0.055150158593684766,
0.73399946737135924,
-0.10562430758385119,
0.069970841919709273,
-0.13787724401922996,
-0.017070899975947979,
0.031256241360311958,
-0.0012466835822139396,
-0.019295344013067588,
0.086553559437768518,
-0.029977640237579282,
0.087882981193020113,
-0.1453972033596313,
0.0093183281264192334,
0.088967838445593597,
0.013661085221784183,
0.73289337376943753,
0.089865927838766693,
-0.043572302356535655,
0.0071631514738736508,
-0.22091029367531706,
0.053338205142076704,
0.13967653912309716,
-0.033746526792402101,
0.020000659534189388,
0.021047524094773545,
0.061083916947768643,
-0.03565451495004282,
0.0055504444126993797,
0.17861527987831777,
0.0070554672087925893,
0.59580170862964887,
0.080693238229491426,
-0.053130892274768353,
0.18881486254520785,
-0.2428000190609147,
0.13845680127544588,
0.07014903200836578,
-0.056882822959458519,
-0.054338640501656148,
-0.085465208481466326,
-0.0063501920185051229,
0.18490207270569761,
-0.031519783127413527,
-0.020735153416743732,
0.13800267693275828,
0.78573706406204802,
0.0912784689321577,
-0.075808423928238916,
0.066182222241396055,
-0.14121624719346726,
0.09508120968472393,
0.042924975213730517,
-0.066400059149621923,
-0.024595090504289062,
-0.00055303012565928336,
-0.065749247913276437,
0.1108766456459775,
-0.2113443050366918,
0.027792552924935786,
-0.11952357912562594,
-0.15663581670107199,
-0.011822105358336967,
-0.13112642482921724,
-0.17448960737629798,
0.0096594887688926448,
-0.016624602004742906,
-0.012177514480777508,
-0.051448415307234797,
-0.017330522094561953,
-0.014240430886831232,
0.094476570577101307,
-0.12929388500874045,
-0.14321191769081432,
-0.088965283261255329,
-0.0010443024696573607,
0.0082982010595406969,
-0.026184730475513535,
0.0036723730819173623,
-0.014982772421199216,
0.020041631513897627,
-0.0031629267929755905,
-0.022453661471158778,
0.005191584898106916,
0.021718213275328881,
-0.004389931754147142,
-0.0030478688583503019,
0.0097689200104357221,
0.0084015865587763663,
0.02233226684378449,
0.322396969316325,
-0.25456892732634617,
-0.089987878023051082,
0.28630802876439598,
0.15672856803821289,
0.17164603828256103,
-0.27123062009978677,
-0.77661980804978914,
-0.043784446270522033,
-0.20503215764378405,
-0.16960956061969884,
-0.79835760801362954,
-0.38491945168821196,
0.011774049724007678,
0.020512227180890949,
0.015062125865039321,
-0.0073236355747769251,
-0.019163501345624358,
0.011304793959891771,
0.0020632837655271585,
-0.048179105732069086,
-0.033651936305079767,
0.006787455851382438,
0.015043414014796627,
-0.0038031133513693328,
-0.013991113693048972,
0.01126151446667489,
0.040822268206670551,
0.00581035276703385,
0.00078341009113072179,
-0.026677796847323385,
0.088992682620208111,
-0.057672786246248622,
0.046254409618830823,
0.014194884496096951,
-0.0044798440588721018,
-0.031963384315111421,
-0.0048316059047373407,
-0.019837873329087447,
0.010899692363085077,
-0.080589385019305806,
-0.013779592220279123,
-0.013236560492900624,
-0.0080109737220366312,
-0.036462022078049508,
0.0064120209754931377,
-0.0034610191578638666,
0.00015005690345859759,
0.036002032671834154,
0.014385836665266173,
-0.016198603667781756,
-0.0026634737888517356,
0.0090592525811698174,
-0.030342690617216013,
-0.0085610947490474543,
0.082995953955303681,
0.80206341953277993,
0.077682843469889823,
-1.2437963769339508,
0.87603281724132187,
-0.60562504570065312,
0.47758107072053135,
0.21369928633151719,
0.0027681582027348395,
-0.23672190394230819,
-0.85542734958626698,
0.2720385342909864,
0.79361522186167233,
-0.82014303567565106,
-0.084812607870725878,
-0.31590188613330183,
-0.16733442211496366,
0.052489629813447659,
0.38066426945066323,
0.016687939823626121,
0.055568130590551122,
0.086730216685931963,
0.053995088114989397,
0.040539370451461679,
-0.16678218970259009,
0.13184605141507724,
0.24142444249058709,
-0.19206740009086379,
0.092728439711215402,
0.34740088412661296,
-0.30309934343121103,
-0.067380719723908786,
0.36815388382969771,
0.20920923611069001,
0.22347032845266634,
-0.28756873527210797,
-0.7975337455598287,
-0.066369738091375821,
-0.21704053824152958,
-0.17206226323990306,
-0.83507927268270021,
-0.47693514118916069,
-0.025607445829327679,
-0.058097389366541227,
-0.21682385746476296,
0.0027682834578461931,
0.16458780094384021,
0.00752048111782348,
-0.022253405231953537,
-0.13856736943503367,
-0.0829649810380782,
0.0015607361501781313,
0.062387878393290068,
0.033543651132357861,
-0.13911393567996944,
-0.026953268541969812,
-0.084646019952213852,
-0.23433068519649045,
0.042427203209489721,
0.16957259900857577,
-0.23167385356508013,
0.042541057935698373,
-0.014951993380701767,
0.095278258771678184,
0.13270600177179739,
0.10693357206056113,
-0.25499908055655285,
0.15798430678621492,
0.14423311075414066,
-0.012218482096662818,
-0.12536028099917707,
0.041611264694051457,
-0.040400228018312077,
-0.10709457350795167,
0.001539126364558045,
0.0023407632236325578,
0.052185904723490981,
0.12678546706121951,
0.030190985370074589,
-0.12182941772837837,
-0.068601976579147628,
0.10620133039726745,
0.063998227905817426,
-0.20737439897356799,
0.10877708825725024,
0.077140470280683771,
-0.17733999112269966,
-0.38415002504706197,
0.145054445117586,
-0.030053172797937875,
-0.006341458871884904,
-0.040154596564713381,
0.027440753394228422,
0.11410225866841485,
-0.14214088841236169,
-0.096549823720399469,
-0.093956439755094184,
0.028364953930815902,
-0.16113727333048508,
-0.10475951690026027,
0.042166006419693688,
0.15878938767106754,
-0.43160279884135583,
0.031309739453507034,
-0.092321683929950438,
0.048679204947498729,
-0.0046632511645844452,
0.055482288441225894,
0.024299338035978699,
0.049775309626321346,
-0.05263718404699011,
0.28742483049823903,
-0.17719093375903588,
-0.11138266049488817,
0.062914599091941831,
0.39776180843532699,
-0.46568493283607976,
0.18281211167013578,
-0.20893160997876289,
-0.018452252296325258,
-0.053649433712775113,
0.096368082670702196,
0.1780504771719717,
0.086099694070481361,
-0.11604189047828484,
0.45306614347497776,
-0.059454619803868076,
0.2233481332211141,
0.11035887420442446,
0.091180354671775807,
0.010194618926408104,
-0.15270168018469188,
-0.0090716330023434318,
0.081154678498930322,
-0.048186773565296701,
-0.089546803148528184,
-0.075159997069772166,
0.19609653511395644,
0.21411104031641731,
0.06960965504509721,
-0.029812475979953609,
-0.12605428680440381,
-0.17085867094797977,
-0.32878692146523869,
0.12276854117536695,
0.028700716057166606,
0.0094224275807892298,
0.049928460934901199,
0.0042244912105081391,
0.0034454650163101884,
-0.023351722893958846,
-0.064235267245911637,
-0.20431714737269688,
0.0067828195963352336,
0.033185465199080111,
-0.040452942169947555,
-0.12044432181919933,
-0.12522080854163403,
-0.035933900225010598,
0.044074252564206835,
-0.065831142179337582,
0.016641158645508129,
-0.25298537923633729,
0.098550014135221436,
-0.039175682138993806,
-0.26084816402265082,
-0.1236700065133558,
0.096633518742973462,
-0.023984625090884507,
-0.030797121993881158,
-0.11380901156882652,
-0.31178435180413983,
-0.0026712125629296791,
0.0093978991350327414,
0.0049950075107046844,
-0.0026407128038860752,
0.036114056591681092,
-0.027488733056990091,
-0.046202281438016822,
-0.23279440361265413,
-0.15121636485281181,
0.0096420020247563794,
0.13632093192764083,
-0.13358618290537569,
0.064466932681133432,
0.0072412370533427506,
0.023218683464578872,
-0.022566683763380488,
0.0045494684930594562,
0.14235972475716482,
0.031974056757190825,
-0.072076036839167287,
-0.23449471567755367,
0.058904377590964202,
0.23369736332717314,
-0.31784490602897497,
-0.030213877305027191,
-0.10460452755484423,
-0.034619699614522277,
0.15904991834770502,
-0.27332050268731817,
0.013315855025692554,
-0.013833477037861974,
0.069168075119106165,
-0.060584816211288854,
-0.065083731805010162,
0.058905063838532327,
-0.15964463757633521,
-0.0064061556633514339,
-0.053892100626133331,
0.12301258549227354,
-0.13135734764118809,
-0.029569503895001535,
-0.07553526340308056,
-0.017080861703937942,
0.0082941137808522653,
-0.052987293740449241,
-0.016349038870795723,
0.073151593634046372,
0.15233207988370287,
0.080745795288957783,
-0.019306365410472315,
-0.17555476701216205,
0.099899496927894779,
0.079053557267486779,
0.014312101050090138,
0.022577323894856418,
0.029219063078448512,
0.24352393742025422,
-0.063169351880991112,
0.15647845858106349,
0.083160600538092128,
-0.016927542756343242,
-0.24240477382945752,
-0.04279214422344562,
0.0092918841563247902,
0.1997977902550086,
-0.4148535755720727,
-0.01410393573685291,
-0.0013632772760147501,
-0.0010781652189172882,
0.01685791225432054,
-0.018272031983174963,
0.0086058071911475562,
-0.0046695919275285139,
-0.0034163242107344083,
-0.002052055071451132,
0.0063820865312331203,
-0.0080458733238006602,
0.0058304984072289519,
0.0065774040855249146,
0.021115177486642434,
-0.00110450386765043,
-0.0056459762200444814,
-0.0055215672758589856,
-0.0070528084136987062,
0.0028481663465279275,
0.0015623901513156539,
0.0017152441913642965,
0.0010127259907747712,
-0.0063292616417944024,
0.00030058821895531331,
-0.0025431127865408487,
0.0059190623193448302,
0.0043094094807001361,
0.0023888269920320153,
-0.0023004097050638279,
-0.0082290662864287507,
-0.00012150228644419767,
-0.0020100903798098138,
-0.006483940672253218,
-0.0093501857414875454,
0.00075270244147329147,
0.0071259387283303614,
0.0014171183074692219,
0.0015973845660957142,
0.0037341947188836559,
0.0086323317503020566,
-0.0089291999317144821,
-0.0063593759731664133,
0.00036028369893306608,
0.0016009640678958095,
-0.0064273122216231401,
0.0032658026349308088,
-0.0024407502829349855,
0.0060757652792134201,
-0.0013559045942544681,
-0.0026553445716230614,
-0.0028985584954103073,
0.00074412247743535964,
-0.0049575934386165525,
-0.0042702199821907068,
-0.0012264282254253679,
0.011237011504615001,
-8.3374731005036171e-05,
-3.2182693874809062e-05,
0.0062160660782659893,
-0.0037298148581139091,
-0.0073505191943933302,
0.0039300640717768402,
0.0066024258193438483,
0.0010615724900562631,
-8.1076823111922528e-05,
0.00034660839737926208,
-0.002052606919181188,
0.0015978588937273313,
0.0028942165608542279,
-0.0049970578925366297,
-0.01152488320194528,
0.0025892027417204933,
-0.006537018807615127,
-0.0034339489349983726,
-0.033696946726842945,
0.012919969891115086,
-0.0050713348999976296,
-0.0049038201971688148,
-0.0013592592229822813,
0.011591608945838572,
-0.0056238268730002192,
0.0080428207108004766,
-0.0055863682816684043,
0.024049574358537697,
-0.00091547677644108095,
0.018920864496143761,
-0.012214068546606853,
-0.021414870582466949,
0.015757646130904208,
-0.0027330580720553391,
-0.0094619353819652592,
-0.0015034865758284811,
0.0088063561980184189,
-0.0032135643939669397,
-0.014819797273881012,
0.016034198019557473,
0.0045872676928018531,
-0.011082590077058949,
-0.0042863932440804428,
-0.011262499700713269,
-0.0027565478674372959,
-0.0030320898937267666,
-0.0058287515586887099,
0.0022558549008040228,
-0.00029766618003865324,
0.0057177656127885626,
0.0076505088655022492,
0.010071950226367041,
-0.0081007877660903612,
0.0077457642403246547,
-0.015883582599068743,
0.005598111554320058,
0.00010168725296243067,
0.0026350916466653506,
0.019887838537428128,
0.010148317485279647,
-0.0046115251535954783,
0.0018028869081485638,
0.0024092122814994596,
-0.00010764546270839798,
-0.0096440093883635985,
-0.0062658940175662941,
-0.00046505045755125567,
0.011562477513511481,
0.0051037116720934975,
-0.0019638925013771929,
0.016885111656645094,
0.00042755459305144299,
-0.0024399392982059872,
-0.0050482718555722372,
0.019519849211343962,
-0.0086349589147688907,
0.0078390871427185121,
-0.0030926432688602543,
0.0086067005758316342,
-0.0071292658194618587,
-0.0094381585838093952,
0.0036546705662335436,
-0.012685545817422877,
-0.010048392436253932,
0.002936924640064429,
0.0080222996380830882,
0.0039849167653909405,
-0.0058081526251879375,
0.0034255671669795405,
-4.5990840315364423e-05,
0.00044161930486856597,
-0.0063629950232330246,
0.002401725896637071,
0.0033854821685196101,
-0.0069878405874402721,
-0.0034579194887032617,
-0.0045057600722500021,
0.00056604547228637347,
-0.0027198521086854773,
0.0052902439651068738,
0.013184424359296662,
0.007143866907649123,
-0.0064667316435681873,
0.0080979872838986486,
-0.0040521841287863023,
0.0022818986633437147,
-0.0048608463328415662,
3.9138247893236608e-05,
0.0013628260030304745,
0.011385068518331968,
0.013730634646229882,
-0.0032415696505763009,
0.00087211010097965069,
0.00071437770634256623,
-0.0078432751249023994,
0.0027884580470111729,
0.0096342121810563015,
-0.0058159116943299815,
0.0020881767690276113,
0.00016994825675928639,
-0.0021591793267348343,
-0.0035188103613885925,
-0.0025108796701770932,
-0.0094745186303631292,
0.0040014577429734466,
0.0031620044159308769,
-0.0039200945508009915,
-0.0013936951939736322,
0.00012616639770133387,
0.011735985314219502,
-0.0016628697021777981,
-0.0022017858941582925,
0.0010079887001070707,
-0.0026482391790730395,
-0.0074440417391929779,
-0.0031189377814103106,
0.0043947738778315967,
0.0045315600967420731,
0.01094115434227849,
-0.011968419165304925,
0.56358461400195625,
0.099155006923711889,
-0.20640358157304894,
-0.3265039307029271,
0.098412670238170158,
-0.0064378412050979071,
0.066925862604000685,
0.026984379297517271,
0.11512539296018841,
-0.047996865912605241,
-0.2159113454726295,
-0.11998097458593879,
0.016569777191658946,
-0.092966225712205294,
0.012522014200572302,
0.47887975359217083,
-0.085581112108778418,
0.35745218226666792,
-0.034066884951917523,
-0.083381144013816563,
0.079894975813850827,
0.061498450452176008,
-0.10930280876685186,
0.081413057695336466,
-0.034319567819560207,
0.19715162492831828,
0.61172138895476325,
-0.14876573359504228,
0.16652329231101021,
0.023799595226590444,
0.67705306687512046,
0.2943205273473114,
-0.02532574291500745,
-0.0381113708669936,
-0.059920596313867439,
-0.077197893842511314,
-0.0054375289254355932,
-0.17717284829532032,
0.029978431749970589,
0.10368846007009121,
0.041855981523111679,
-0.024330945341122328,
-0.0043672807155713004,
0.26234133694327338,
-0.10478446546154832,
0.34032194125752041,
0.094499771082380293,
0.026591018959186304,
-0.016406773430604944,
0.075394905591046224,
0.034358039331651387,
0.063622420113570791,
-0.24944605610891477,
0.069631413131986022,
0.12354382093095273,
0.027816267176515166,
-0.018013421307893723,
-0.01102137602557967,
0.22727999132453711,
0.0087165071449053708,
0.39213271954198642,
0.018086395651412908,
-0.041279547167649068,
0.074899508838774193,
0.024630417853907745,
-0.062287115706688941,
-0.0036561382809426821,
0.062088598515868912,
0.097188926645330909,
0.0074563016040026303,
0.039737391114915484,
-0.070292224527752439,
0.33422009429380423,
-0.13052493983127428,
0.11033984731732843,
0.40805471953120948,
0.0091281379142141173,
0.1166231869268114,
0.052035913370241806,
-0.026028424223167718,
-0.14037517987188111,
-0.083604912732951661,
0.33013315858726194,
-0.052035813471005006,
-0.074807180823272063,
-0.14088914775548889,
-0.043571191113242556,
0.04287041805788297,
-0.093698477610248618,
0.074391247457236201,
0.45448221909030834,
-0.10980187666240275,
-0.055803793521768327,
0.21197500641335243,
0.15122802544243349,
-0.053130481399816798,
0.030980601540230704,
0.23947580970190216,
0.035104026832683988,
0.15611974451290875,
-0.041142274068808889,
0.07994479883883357,
-0.083781662207494723,
0.0061614500944717045,
-0.021446008270306047,
0.61966334080277419,
0.054862018154276992,
0.012556886584234834,
-0.14797501755522863,
0.080754305380796865,
0.095937339403012953,
0.033656433569489767,
-0.085225310665318438,
-0.11777721493204729,
0.126495551720682,
0.011636124183464235,
0.14159719809276977,
0.0089912329054701885,
-0.016075057565028767,
-0.11004043224495166,
0.32488328873962058,
-0.031099126281241701,
0.12189784755327797,
-0.11540447512916041,
-0.013350304891058488,
-0.16506890322444673,
-0.07155386051102712,
-0.27752882103243492,
-0.10143090329395722,
0.063769325469345897,
0.046016851948821672,
-0.028007109638858021,
0.023300146331125701,
0.09718788776656552,
0.050325243676265639,
0.34859847217887308,
0.14402439186303514,
-0.0001164764725302272,
-0.2091383646278992,
-0.11104914728901837,
0.054770353774593668,
-0.1135656531711505,
0.14232805724974038,
0.41514974930973464,
0.017132534866930428,
-0.10280085706862684,
0.060721362179665679,
0.045361607894412431,
-0.093407110009706931,
-0.042183140725834005,
0.52282961539786366,
-0.13769954555483493,
0.20262827009763074,
-0.305623749687986,
-0.13374778799972592,
0.028003278033071261,
0.0062729952797163091,
-0.18613741791270566,
-0.061113555072631789,
0.050716989614241599,
0.087538221542704062,
-0.14801001929540808,
-0.017546833826790873,
0.13513408457747617,
-0.063647362117362521,
0.53896013000031273,
0.052294824368421498,
-0.083699870662557421,
0.024126793569866571,
-0.28464636702813817,
0.050880348521160614,
0.064796731434761626,
0.0012018733007486697,
-0.041122142556997324,
0.023692862800722879,
0.012107166492298184,
-0.023017434388460128,
0.008222086438512851,
0.26341264050065255,
-0.10186207368182235,
0.41768372476943783,
-0.079735599647579231,
-0.082487277027854231,
0.15890804859871271,
-0.022014966089467326,
-0.0017741168432985034,
-0.086817390867317906,
-0.035954486690730272,
-0.032925183174304463,
-0.04211765270399602,
-0.035653723513866684,
0.075955489885768043,
0.06967914046125738,
0.11156895781097584,
0.0063705743597029674,
0.44943113252968442,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0.0090367036148776662,
0.30133014834994754,
0.082609296870016127,
-0.12166565952392182,
0.22155910235434659,
0.14879923485771177,
0.33341667731124991,
-0.40537591304243892,
-0.67312249161043369,
-0.053564206486067016,
-0.026959917162327145,
0.36360500397884044,
-0.73364032581879157,
-0.71502025236534028,
0.0080821572229474239,
0.056382725898308908,
-0.029985719506579071,
0.017659230818561557,
-0.034205386637764193,
0.0054465761424680424,
0.0052796522337942124,
-0.06508586354679427,
-0.050136811534255699,
0.017009144001016361,
0.026180922611343815,
-0.029934900230370761,
0.016982626241384701,
-0.006574739069396855,
0.023952032068813724,
0.012647695731010739,
0.0093693517398773171,
-0.036677783868941882,
0.12997129612116176,
-0.036665311333163753,
0.050649918286968493,
0.023790868379627916,
-0.009816328701864557,
-0.032983820625316893,
-0.0022305813865410719,
-0.040697895688978462,
0.049997194905106346,
-0.12246998035009897,
-0.01388572744685483,
-0.0064228391684026083,
0.025377073025075504,
-0.025755085229439579,
0.0067557535454664816,
-0.0082696519514533096,
-0.0078961740869197359,
0.049475561072710013,
0.014983772449636642,
-0.021218004762943547,
0.0022194649801333759,
0.025179312764350058,
-0.025816093360506182,
0.015326110816754508,
0.060795716027260013,
0.15511995166839215,
0.37409471054188476,
-0.87266739418157147,
0.7745183247675187,
-0.60956450545581942,
0.46469476092091178,
0.41788986918408927,
-0.1654884610112399,
-0.18761864254932833,
-0.28856103723667431,
-0.59091896362232821,
0.89387624110810171,
-0.74742171025126825,
0.11685237081888476,
-0.13214436210997602,
0.039014559276145631,
0.17675301469176255,
0.1774351415401795,
-0.12023705851653539,
0.069454833331511978,
0.018507728597385694,
-0.01984144371588863,
0.0030886282452036733,
-0.068619056627330879,
-0.042024804639115676,
0.25252021901990951,
0.050032838464846935,
0.035702028983817816,
0.32141389299456025,
0.030489930128521605,
-0.096968168307181052,
0.25937935621099689,
0.19500768173088426,
0.37037126353210931,
-0.41946739697092089,
-0.73130142545283139,
-0.065720355425355495,
-0.041290427638262982,
0.32222117475151474,
-0.78085537535825389,
-0.77914654615828183,
0.046298242980829303,
0.042035019995573887,
-0.1586242511528792,
0.18811365928547105,
-0.035633604229831396,
0.061604653746251757,
0.0063884337217984689,
-0.21055733575216465,
0.0047706793625920865,
0.094322096558779961,
-0.017802131659355167,
-0.017734883964030557,
-0.030196519093601621,
0.014771322872602152,
-0.081677914267934776,
-0.27503556953772496,
0.033573136444807992,
0.15429875910383942,
-0.19506267485888351,
0.032118080161376621,
0.0053405390712047279,
0.051811905278376917,
0.078507511615305239,
0.0045136404340062964,
-0.0012411399098423261,
0.18427999101322753,
0.047791241032958745,
0.12766796774169459,
-0.23161050957002174,
0.014296506661208292,
0.2566767102644037,
0.021398777366131255,
-0.24119724304610937,
0.042875667153361108,
-0.026229203461055381,
0.21141558458954621,
-0.016771089038552706,
-0.11288966907800224,
0.0057890765963039071,
0.24132265271811915,
-0.084040556633718844,
0.038399289797220723,
0.18880235412681465,
0.019267072867758899,
-0.33943758912574401,
-0.17765069905029146,
0.21943287022512242,
-0.1295966574753461,
0.050386835439874544,
-0.060205868479674719,
0.034778802923992061,
0.092052698581544912,
0.0043655453549186112,
-0.30499160022393706,
0.10301177159282375,
-0.19047709669334839,
-0.2234763826531547,
-0.0079109357936096147,
0.26279006292066248,
0.15461867720337397,
-0.38292510293433368,
0.11853574747022894,
-0.11069994292791922,
0.014342835914615668,
-0.020778472395179638,
0.0062138660215600603,
0.038764268193992354,
0.37137279554979097,
-0.13263713588681619,
0.22699057051152619,
-0.037381930367704923,
-0.0050339884777539888,
-0.060576876640231939,
0.3369460483633383,
-0.4645906683132629,
0.16507548693221752,
-0.18196542945101027,
-0.10800597206463661,
0.0095309376697318895,
0.12851332620731656,
0.056763088376102042,
0.28706745069318146,
-0.25123652218278203,
0.42424206410746224,
0.04103317115296793,
0.087647604435687379,
0.040656499313393754,
-0.020622825659237676,
0.21516249965002385,
-0.14654712536606027,
0.049389924468613934,
0.083318873288067377,
-0.023527865987351688,
-0.081019647320757601,
-0.015072456528032895,
-0.050394826936342278,
0.25973051413407583,
-0.16935952151074898,
-0.037636616487498942,
-0.0274988614514158,
0.099222629097882653,
-0.088758225224091852,
0.063695032123639569,
0.00070108965888490238,
-0.025658430546702561,
0.15424415846488795,
0.014344523928522566,
-0.030237939233227491,
0.015397310917353862,
0.033108814740810545,
-0.065015081491651486,
0.023498092252444733,
0.0076192217743472988,
-0.011554652134454167,
0.070071823400299868,
0.013732984003780284,
-0.091584722696018042,
-0.011834349118031731,
-0.058527339225958618,
0.0092091587853662983,
-0.24069053471685184,
0.023656642973295401,
0.027531990834736553,
0.028594443186543202,
-0.014166591851572083,
0.019162133947978877,
-0.0072569352050222725,
0.01876131911461992,
-0.056229845617930291,
-0.084107583263632615,
-0.037293635764842535,
-0.005596422517467929,
0.028449631581299588,
-0.048163186555820671,
0.020792399301040258,
-0.002917006340074932,
-0.00095726122511650155,
-0.24289501079233394,
0.10667072501795076,
-0.029529636473141743,
0.078208572336884649,
-0.040070650534974189,
0.098855833818181416,
-0.14799013050873605,
0.11379252957112615,
-0.089551417895050861,
-0.013615164042349134,
0.18910094846130029,
-0.05639757606122564,
-0.18041498136300557,
-0.18519268953721524,
-0.12849628957833259,
-0.069559729552583119,
-0.1575472338006064,
-0.19379396149177128,
-0.062640500529606555,
0.18034640210392727,
-0.02012170983369296,
0.016920081015573542,
0.041305813667683683,
-0.014696497489172259,
0.11942004717894233,
-0.010471046632528458,
-0.20902092542453776,
0.088686709560232016,
0.12485061301750633,
-0.12099044374131279,
-0.31230843122026081,
0.16438375056650301,
0.027352687082567929,
-0.15294355264318249,
0.06545740045769799,
-0.29370057997201721,
0.054407605392126426,
-0.08635089145637348,
-0.062563982097529822,
0.033902651749401234,
0.19241513668893395,
-0.026873246878718855,
-0.013066727996987378,
-0.10066319799883484,
0.43421079234521692,
-0.14411147546586014,
-0.077955524835358891,
0.23544257705781552,
-0.17650194432544355,
0.31612816465965604,
-0.039876177025339889,
0.088811206189571362,
0.19367352669893551,
0.025220957299141665,
-0.22339986493322445,
0.043948196243950556,
0.09414492617222775,
-0.022648188838932947,
-0.41238023141592323,
-0.014349793010815024,
-0.00033655761091563077,
-0.006947966081808781,
0.006166439698568291,
-0.01485200306427902,
0.0024475691948220059,
0.0010166512314232681,
-0.0079033770977637793,
-0.0040012686802767452,
0.0069312829053116334,
-0.0007066429471777677,
0.0024715622959270694,
-0.00079987754107518959,
0.015919030423140933,
-0.0046721417894481183,
-0.0016254416788034263,
-0.0061510899240549161,
-0.0091154615729378673,
-0.0080453975797751855,
0.00063909825859255899,
0.0029753262775690536,
-0.0040401543278433772,
-0.0075228730411392346,
1.7956696470994164e-05,
0.0079982812548663827,
0.00659570411983261,
0.0031372542363868714,
0.0087216957707001094,
-0.0015828579415994469,
0.0005679066147185331,
-0.00022830293126919709,
-0.0033469781232556691,
0.0011237093827085713,
-0.0039830004939144254,
0.0028112415863367898,
0.0079360179399088453,
0.001641747423465973,
-0.0062383175276404575,
-0.0024962861170301971,
0.001809212455467186,
0.0005603515442824113,
-0.016078341677616945,
-0.00058746533919587941,
0.0033312661793994816,
-0.0051464326678046643,
-0.0046331674039480309,
-0.0061869663408286087,
0.0046022335509474455,
-0.00087974171938896384,
-0.0027536590205572988,
-0.00072458339162377041,
0.0051173876279032591,
-0.0018867980188815483,
0.0040471461194998551,
0.0018327339340018936,
0.0099270810037953815,
-0.0044206207378895352,
0.0014803385696278057,
0.0043602861747380596,
-0.00032980274882367654,
-0.0091155041474818167,
0.0029581814063809669,
0.0025965887466203067,
-0.00054333819780754864,
-0.001968984567176698,
-0.0011210225640788728,
-0.00064081995783354896,
-4.0116176356869998e-05,
0.0010348659155492387,
-0.002023761448148741,
-0.0086938906619302599,
-0.00095656154550025334,
-0.008410017491516826,
0.014047013818664664,
-0.055122744716203299,
0.0081156438499461591,
-0.0075839275264018031,
-0.0049986095259957636,
-0.00377969116846233,
0.013292598732746963,
0.001877171263857136,
0.013168812763268971,
-0.013204638571217762,
0.047038161752961306,
0.006639957444137248,
0.0045848533555430341,
0.011844997835186092,
-0.013557782642876021,
0.030753574375344237,
-0.005369220557220473,
-0.0042428435917363262,
0.0028300512599054154,
0.0061975004521619553,
-0.0075586477419661629,
-0.0027394139076328222,
-0.0020980197703179314,
0.006817555451787664,
-0.024912986131229258,
-0.0036000626068556098,
-0.0033656853203586313,
0.011158864174808237,
-0.01048321583235886,
0.0057951565877484377,
0.0014394796114446,
-0.0036683567520076001,
0.0089431539990590826,
0.0043195548847881097,
-0.003686788451174833,
-0.002737597591684056,
0.009452519099903715,
-0.0097567238498592595,
0.0036511678030209166,
0.0034966723915285458,
-0.0031970372318726862,
-0.0031380300811085925,
0.0031428511106776072,
0.0033419779194205548,
0.0010627490819874964,
0.0028312828954824708,
0.0034143527294948632,
-0.0075897125791150634,
-0.0021610335781636616,
7.3331537361157092e-07,
0.00070082229993830979,
0.0039464141217974286,
-0.0016033497448157187,
0.0070706251234212304,
0.0019379402751936359,
-0.0018812359887139547,
0.00095451071051259114,
0.011143728925141838,
7.1751377778172214e-05,
0.0048180156709378315,
-0.0045829197666463197,
0.0029272916025314603,
-0.0069012975182317542,
-0.0042958496129718911,
-0.0093909657256906875,
0.0044994993364585656,
-0.014630225858119942,
0.00015461053331568489,
0.0085840972986672304,
-0.0023384301823585743,
0.0058071629307202737,
-0.0019465827605599489,
-0.0052963079684045997,
-0.00046056548808453841,
-0.010719869263947142,
-0.0051343134164497381,
0.00038202024429597928,
-0.0041071071684207492,
-0.0039451142071922889,
-0.0016410350045340492,
0.0016268090329183335,
-0.0019276705406046631,
0.0010411012335060483,
0.00079882400618499637,
0.0077385320784072341,
-0.015998690266170075,
0.002411601739744567,
-0.0023002834642353608,
0.00010967914839839255,
-0.0055473264727032697,
-0.0017769203310374362,
0.0027866073035856045,
0.0031890030362656499,
0.0055867011256666736,
-0.0029386954975722116,
-0.0015311234805895947,
-0.0020663797879072812,
-0.00047472650356096443,
0.0046917240257617742,
0.0070783932732101521,
-0.0053029945064561046,
0.00050568466351181109,
0.0019079516649303137,
-0.0037706837923504113,
-0.000609995621738034,
0.0029075106378008398,
-0.0053902088656807368,
0.00034740028165299134,
0.0040957158212752672,
-0.0010476893979194117,
0.0029058622830296908,
0.0014616248946594914,
0.0045067019409948325,
-0.003648608971396699,
0.00088758782997718009,
0.0023702519763267454,
-0.0031545566508743004,
-0.0029826886381150199,
-0.0022122425310126068,
0.0023007116693325928,
0.005093193808517027,
0.00034586553354811286,
-0.013735080120149287,
0.73659770748341791,
-0.06484551575675937,
-0.0047995965153494781,
-0.22053659986607788,
0.21504605588777825,
-0.10210170290752385,
0.069829857683510604,
0.054770091913042752,
0.16345001453264002,
-0.064486407852417771,
-0.12115471263541744,
0.00089054693290607377,
0.095349137212073484,
-0.10836856414484879,
-0.052974155596001292,
0.35355610598778775,
0.16616913537824379,
0.31896180627204368,
-0.1661589830940591,
-0.034439521263628634,
0.036882111129071422,
-0.092114134912787013,
-0.10345974170622131,
0.018373464579558286,
-0.050369086967640184,
0.20280033779128712,
0.34937445536057637,
0.073988142627536099,
0.12262122684567466,
0.02142385488562823,
0.54091255049008213,
0.1531932219129705,
-0.14114528681697699,
0.041971061350079338,
-0.062771795785576956,
-0.15160677564860872,
0.044286658229336591,
-0.0057066201958047907,
-0.017822838626223018,
0.025848384817894695,
-0.17115444494484164,
0.14075824610668122,
0.083306209670167761,
0.10183439149098408,
0.089554884291396727,
0.44647731873733043,
0.1606454526714704,
-0.099368969775977492,
0.017065702651064284,
0.19316935697897417,
0.015439089035501969,
-0.094613327081543561,
-0.094111525465383164,
0.023412413162994045,
0.01983562369992722,
0.017453841233298035,
-0.14317420888800331,
-0.017728715497908769,
0.21647044692626577,
0.09099701776979352,
0.4517089656341271,
0.060239966432007713,
-0.098183149694561503,
0.076621837939402082,
-0.0020249445602379293,
-0.044341398950704165,
0.035756851213529915,
0.26497490053083766,
-0.051283979260243528,
0.19378348467728476,
-0.070195411865463603,
-0.060623860099978742,
0.24935554030883372,
-0.2321752878144108,
0.30405509007979742,
0.4738407682612833,
-0.013175088790386038,
0.15519039432683271,
0.16346377399530948,
-0.013882049981006707,
-0.11890844436321464,
-0.2149614254570956,
0.44407189062638541,
-0.03890951615031326,
0.090123527315951052,
-0.034174378012780358,
0.10211039466054604,
-0.28299278858943822,
-0.11121906362567167,
0.092452234015435245,
0.56537090514172372,
-0.033621145857667158,
0.091603019308684502,
0.070288317590716798,
-0.027328369608469738,
0.10283662935460908,
-0.17261240348437973,
0.11930622183941014,
0.092962603931175808,
0.023587378297469375,
-0.16111398443628225,
0.20205928289853931,
-0.084409726130129772,
0.0048753265064609289,
0.078086514625736611,
0.50421460142482055,
0.028374991268895366,
0.068996729753566896,
-0.089871982486465649,
-0.039648291642768473,
0.15802579222671734,
-0.027862898563501191,
-0.044872227978154579,
0.072168326688142936,
0.20728711048412671,
0.0084170690483286979,
-0.16658976868254652,
-0.037670206746716429,
-0.047538418291990542,
-0.11160197535693116,
0.48150622503635515,
0.042961616819688908,
0.12184979647075116,
0.051107464022039632,
0.016867628707432251,
0.010614063706169904,
-0.16247585060000416,
-0.15805684607791459,
0.12281549518417426,
0.21707822018451972,
-0.081714879513686445,
0.024367127857791038,
0.014139079531090618,
0.078272306428649754,
0.077334358849948479,
0.6346004322007347,
0.12823041764729029,
0.16654697217723463,
-0.32369499666926704,
0.15917391290467164,
0.14224716008264399,
-0.15547414688739206,
0.18274222134883589,
0.084014402261268953,
0.019790136000146393,
-0.19386764515182234,
0.077005582442977158,
-0.036354580585691035,
-0.045414045117148229,
-0.043930462323163402,
0.41372915070538152,
-0.10218665823648836,
0.026895567387640099,
-0.10376910193465902,
0.055854623924514395,
-0.095032677785096636,
0.034190382082784847,
-0.13333290698571443,
0.13057713201611357,
-0.04441438760306015,
0.13833240103267599,
-0.13558691257717759,
-0.019160379788106426,
0.047746199163645704,
-0.015467561726444683,
0.55111686383378455,
0.17124360024156382,
-0.2452809639363244,
0.0017617356604442834,
-0.074878740253743373,
-0.027962548159804063,
0.10371266620749905,
-0.06665502326512894,
0.026624796771933971,
-0.0050468624210529113,
-0.007619576835748351,
0.022512657799184158,
0.067734326851364143,
0.14388345055351043,
-0.020848438334529665,
0.62053971581696943,
0.015841224588535686,
0.0062842243349397284,
0.0018586668746747408,
0.072402001586081344,
-0.10670404975785218,
0.099992539965026384,
-0.02428126004438998,
-0.010078575934881562,
-0.005890264312567995,
-0.034603294308101336,
-0.080835510810542702,
0.070490803237348118,
0.080103483032226086,
0.050588470562421148,
0.37920439982175735,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0.21674657595111865,
0.40270406022961064,
0.12862149360784031,
-0.19215621551563536,
0.11074498874660564,
0.11461513518123906,
0.56593096445837321,
-0.20945685833794553,
-0.57155108063263449,
0.049886211062595054,
-0.31426115907505309,
0.17567263135787947,
-0.41287740693118652,
-0.94245664761662318,
-0.0067918587496412072,
0.074786688390120953,
-0.041394427105522616,
0.034170224742163476,
-0.030806808654625033,
-0.011573305729068851,
0.0016974197658434736,
-0.11504251121425821,
-0.052710703727537417,
0.016389489372279853,
0.044969539946311352,
-0.043149341605722161,
0.054020721211150313,
0.01864844594620093,
0.027152125277761344,
-0.0060622510257343394,
0.012238198447634239,
-0.053050860018906063,
0.15084622289163757,
-0.020911996773373329,
0.042729542844773594,
0.025661773981976679,
-0.0078740539172655472,
-0.040674345196316762,
0.0088749173766943489,
-0.04292290933441241,
0.060938768874142728,
-0.13956954410744307,
-0.012460238738739278,
-0.0040080589530506524,
0.036902973514356743,
0.00067668249116186146,
-0.00032792230210474782,
-0.010402524215617001,
-0.012520514034934956,
0.062416271605050019,
0.01719469549527966,
-0.021414834360802548,
-0.0014932553392256137,
0.039366097230504868,
-0.024763338055663907,
0.02167017556925329,
-0.035584755510484893,
-0.015473206397792507,
0.81131257943278146,
-0.96119599832770342,
0.83695891038439263,
-0.5155144482687164,
0.39992683595278389,
0.3178112003448077,
-0.045704854768835693,
-0.060267062549532617,
-0.14967236506466455,
-0.68884955022136007,
0.86541118613118351,
-0.53577568134297893,
0.18359023119857174,
-0.26060082191915063,
-0.05834715450347755,
0.17631515106176099,
0.13081429057166405,
0.064283977383454025,
0.017500282472684904,
0.17166042782088731,
-0.015794288519616999,
0.02254117340668519,
-0.077802272592455701,
-0.077487186968474106,
0.16410266926506342,
-0.15011132696875734,
0.12017430815159991,
0.53092480602757108,
0.13345843190683895,
-0.26230920806285768,
0.36107580266032391,
0.12648171320530552,
0.53453378040204513,
-0.52747823288603168,
-0.59763604472243759,
-0.070735613859220045,
-0.25912129647321125,
0.24452319571408726,
-0.62968157402846936,
-1.1159504686015078,
0.1853264597909314,
-0.21133460200451581,
-0.34285910884291304,
0.052281657643945892,
-0.17956051480566285,
0.046606587293862231,
0.06709215921924111,
0.097868254206995492,
-0.089708839534682921,
0.14079618038286695,
0.025986143695489596,
-0.048776142023080761,
0.21972059648721121,
-0.014296793962370406,
-0.3455514340465996,
-0.13767509691821558,
0.1265062823656542,
0.022943218206255476,
-0.010290492728765066,
-0.0066332940983911647,
0.11273252035537754,
-0.36253796058272519,
0.051953258296078005,
-0.014220834570414027,
0.0025527135072091517,
-0.071640766440449283,
-0.23810816437784779,
0.44359368915152358,
-0.3448481318665782,
0.15657876812211921,
0.21151581653910045,
-0.0071244991420880222,
-0.56874053574162475,
-0.056691671257673694,
-0.072427878427122241,
-0.020467825991858389,
0.062451345208395542,
-0.013180779767384045,
-0.039737730269433225,
0.37793508483626348,
-0.28220321908797252,
0.24077847034926858,
0.26812425247301624,
-0.10416587941161828,
0.07106769708210868,
-0.30400587074154456,
0.74943447193945811,
-0.057325255162792431,
0.17025608335300643,
-0.014441293947079589,
0.077088670404109896,
-0.027864090601519041,
-0.13222501766111611,
-0.41397025453038161,
0.18368834195991848,
-0.35191662772210847,
-0.39349641680497499,
0.21448693158269222,
0.023190305562060861,
0.22053802897524449,
-0.7315917112049608,
-0.007955706657668201,
-0.16696082177220958,
-0.28629355503652337,
0.018017714953552377,
0.019123197603056735,
0.082630865815963919,
0.41043665358949211,
-0.34312838025458292,
0.43104675062499936,
-0.23149815302591878,
0.078719751393636239,
-0.19731339003925816,
0.27814938946668166,
-0.48359001984105088,
0.16151110187221504,
-0.20354431597675898,
-0.35751818453560896,
0.031832071329576779,
0.034194146520848491,
0.11013139886758408,
0.33850055791767047,
-0.49845381596706595,
0.46268450733664268,
0.053918434096082671,
-0.0053472909575148523,
0.11014029349403426,
-0.14018135119131328,
0.24680971511645322,
-0.062536121296481381,
0.074735516848634873,
0.090911184042114554,
-0.016578302359106692,
-0.037557370196699046,
-0.042630240781482226,
-0.15930054979451802,
0.18985039522345323,
-0.23669190847287847,
-0.10269483191200121,
0.048406998000971778,
0.12535220180173615,
0.0052674075871028611,
-0.044549904949506731,
0.015298961074895872,
-0.052347527747941353,
0.16276313310521828,
0.048369316418810968,
-0.032600929220337707,
0.0081093510180199422,
0.10072556513785297,
-0.16930093133245025,
0.1159395504135403,
-0.30401740499492802,
0.34634944785721694,
0.30840976786275848,
0.05022894666530936,
0.039409383486755427,
-0.052491803594060207,
-0.18021410064407703,
-0.45858048472715052,
-0.16960967076848082,
-0.06860424331256737,
0.085696135540715063,
0.18217946033702445,
-0.65609097034874875,
0.2761555426733025,
0.047335527451222589,
-0.0072375542038224244,
-0.098910662794029935,
0.069531922204001256,
0.20904748629610234,
-0.063985034914066111,
0.039807554653999724,
-0.075633519092168561,
-0.033934536229281151,
-0.092360446568005197,
-0.015113064477379898,
-0.12561822571054829,
0.08376375460639443,
-0.16619512828212338,
-0.22926641696920003,
0.28482252423124266,
0.19636830469918132,
-0.34990332449346578,
0.37618999348309951,
-0.1932142028616925,
-0.19023984854843198,
-0.56496310928466553,
0.054831077350472039,
-0.38483411565552428,
-0.090758807621246315,
0.20182574689181054,
-0.54593619572407714,
-0.44792088459549562,
-0.11311355046535915,
0.032912732468772223,
0.19972736003085395,
-0.016202189551710437,
-0.16496675218353657,
0.18390023383877815,
-0.14864897037650229,
0.21507725048076057,
0.11761271966965961,
-0.14265962939971386,
-0.051600316273758016,
0.45275092785606497,
-0.35885458541956855,
-0.27387944436228057,
-0.22383468417013155,
0.18255771074965937,
-0.0075502139800191622,
-0.18358038652316433,
0.093379787496908964,
-0.066720005133381069,
-0.051580135874224962,
-0.79457698166995372,
0.11715136548972149,
0.0070249333107043517,
0.0422230360516841,
-0.07666521775952985,
-0.31549489982779788,
0.4311797318895722,
0.25133520710045754,
-0.16318415667605179,
0.132252844373973,
0.015630893011640397,
-0.17030413285737162,
0.11044712402127613,
0.11394307340028717,
0.81774559267229008,
0.019955680485185184,
0.093291376145152594,
-0.17277049962587623,
0.11819865757699199,
0.09820678323096757,
-0.30051094663286693,
-0.0062785774656190637,
-0.0024212056095342894,
-0.0014195218140589311,
0.0066384046199190723,
-0.025232839011340123,
0.0032194883475269312,
0.0005144566307239499,
0.0028102893873004704,
-0.00022852556700110187,
0.011215177271416299,
-0.0053058761339453029,
0.0069067487901983693,
-0.0051363541839264237,
0.016823185586843859,
-0.011605845261608483,
-0.00063074257335970845,
-0.010584117118769961,
0.0086226557664111914,
-0.018006928828378708,
-0.0031414481329823702,
0.007327150146129488,
-0.00053490381954410682,
-0.018429163982574631,
0.0057698942459351093,
0.010373831482541975,
-0.0083326066978832367,
0.01012520137985474,
-0.0011298762099041606,
0.00084024903793549486,
-0.0045351191208316361,
-0.0012783454418966828,
-0.0034558947275040836,
0.019047270846779953,
-0.003544270731844189,
0.00074173215559956572,
0.0032958719016365277,
0.0023542009990270359,
-0.014650424301243645,
0.0014912645843030922,
-0.0061672620979667525,
0.011275633036682943,
-0.038734606149762277,
-0.0059324391562304507,
0.0029449547933213145,
0.00013446810589003394,
-0.0076715592357659681,
-0.014559394049584794,
0.0032459248110435135,
0.0021477582381021158,
-0.0033380855617087188,
-0.0036603764154053559,
0.007708060249398338,
-0.0034028509688329,
0.0038093999394866866,
-0.0067639885553133581,
0.022959518365508254,
-0.00078115201049421294,
0.00014252723459510456,
0.0014606559079583484,
-0.0043017924294315793,
-0.0093962271681674071,
0.0032212354046133908,
0.0035920227889759434,
0.0024045434159197612,
-0.0012928366090132854,
0.00095355978170790661,
-0.0027685172017923071,
-0.0030323528164743307,
0.0040398928990978888,
-0.0053482498618321753,
-0.0039195860257194562,
-0.0021635532312739925,
-0.012995223369398224,
0.024054599472654294,
-0.059048426007203059,
0.006392262859021244,
-0.0051339579208328151,
-0.0050934978345462166,
-0.00092997031988273241,
0.011060125881390997,
0.0016758012895496637,
0.020992096795272079,
-0.017229192164040431,
0.049761329214945312,
0.0018783825362020724,
-0.00099981394617047444,
0.0045422543729345755,
-0.0093111289516024601,
0.023547965688972439,
-0.0041716569768063261,
-0.0040794972817360994,
-6.9729131072690268e-05,
-0.00068700502617077472,
-0.0036938892300637989,
0.0024075412898144971,
-0.0080456563921016029,
0.005903497389766952,
-0.019927792477047325,
-0.0067381571166970815,
-0.00083131760826779403,
0.0061489898046079355,
-0.0055252648472139849,
0.0027093309295511203,
0.00029492525500511194,
-0.004561606454353136,
0.0063581493834396798,
0.0021761065705671314,
-0.006631523846928185,
0.0018840027330834653,
0.0064501355825236405,
-0.0021934538361962166,
-0.00022411795199248652,
0.0032106244596607201,
-0.0035876619984398805,
-0.0030549040169647861,
-0.00044486937905314827,
-0.00011529889744066969,
0.0030419680683224527,
0.0027803965772228885,
0.0066645647748471955,
-0.0057097182341219422,
3.1453468156251259e-05,
-0.0034283673688010243,
-0.001246772262864097,
0.0064123421337541802,
-0.0062765077730075119,
0.00887009264479636,
-0.00030360380371263637,
0.0012041248918276191,
0.0010842967999912763,
0.011417110044885657,
-0.0001347632663594443,
0.0082699218393760977,
-0.0014437067528338631,
0.00068093606242196586,
-0.0055986842272605138,
-0.0020448788068988628,
-0.0026821635627262918,
0.0033575146482503495,
-0.014172123161935925,
0.011471875583208481,
0.012033600716015879,
-0.011275828729538679,
0.0080167610416142891,
-0.019027332644904905,
-0.0079897457044959801,
0.0032403198845747253,
-0.0037723646390049564,
-0.0067758455093674397,
0.0021631764681780204,
-0.0078296597268918289,
-0.007183920944761963,
0.0063013591384730406,
0.0045732633530168017,
-0.011231661123070136,
0.00019500679826578532,
-0.0017457525955273006,
0.0037229547758335802,
-0.028451173492995179,
0.0027067113788880946,
-0.0056739733264506206,
-0.0062328820908643823,
0.0022966654064447999,
0.0037003526673437107,
-0.0032398771983507906,
0.0046791379807274427,
-0.0011124533591654459,
0.0029503181198799271,
0.0038178704854993977,
-0.0029927563198869842,
0.0020645370864585668,
-0.0089389723709399054,
0.021013394697138872,
-0.0048723132731043972,
0.0056035862939553538,
-0.0016994931030806628,
-0.0062622418001328428,
-0.0054157022603249809,
0.0011115554131314554,
-0.0065479699671518888,
-0.00098135159776669909,
-0.009315700970953137,
0.0026078835960606553,
0.0032659337907594865,
0.00041855295821060292,
-0.0028521070231586295,
-0.0053005694035759398,
0.0035397478103206042,
0.0016218030449997084,
0.0015238062998726017,
-0.00097682749821442977,
-0.00040545133835285813,
-0.0012058719982863124,
0.0028669163362121447,
-0.00059291659925751836,
-0.013834234200114513,
1.0234797728510434,
-0.49972082478480917,
-0.26057736846523788,
-0.35614982584408095,
-0.57380173021605352,
0.10455073453306378,
0.029897860566462025,
1.0476315110301686,
0.060977281122704258,
0.20746098409169186,
0.040948303485465222,
-0.052601120859468345,
0.72028574607581797,
-0.013629708364761899,
-0.28177657306182385,
0.52333306955714964,
0.50692767948845963,
0.21532580092278736,
-0.13987573662063052,
0.082809033765019358,
-0.0068611769607103412,
-0.33405289332944488,
0.016144508721164467,
0.005529490425371728,
-0.22974382192982004,
0.18741897230711235,
-0.55316672692047952,
0.42905428672877299,
-0.074390776138923587,
0.13787140232341258,
0.51690054857654322,
-0.28769085561216418,
-0.065510529603008544,
0.13184262478305067,
-0.1121419453492194,
-0.53204291786134983,
0.10737650171779935,
-0.11660842994196084,
0.18108344977490845,
0.026956675632118135,
-0.23120046692170343,
-0.11349336241549658,
-0.13527213734938978,
0.24255245975425627,
0.34411697257650659,
0.070456365326834969,
0.39253073014185408,
-0.092146823982942674,
-0.051295293691203898,
-0.31460079061676771,
0.14688579640199165,
-0.15589062266179898,
0.038530094608259041,
-0.14986318780453661,
0.068695409510262637,
-0.14795886857258511,
-0.29644442054697911,
0.15460573815119802,
0.20307382820631562,
0.16340716891286253,
0.37124696184882017,
0.016498109773109351,
-0.10716246277952769,
-0.1512240553789494,
0.093517360671844713,
-0.0055316263642622892,
-0.066178203954218875,
0.15370821080819722,
-0.076931857416370708,
0.24707371925526078,
0.77496620903208668,
-0.72712957935852807,
0.034172789537809237,
0.32173023526927469,
-1.0796790865628465,
0.69550752648163583,
0.34121863935227059,
2.097375891251601,
-0.10725265788696026,
0.70106322135648802,
-0.50057273365417876,
-0.45432335995277112,
1.1379776773112806,
0.54450910972024846,
-0.33197975524007972,
0.23335533715616563,
0.41328083721644082,
0.03748210379659845,
0.24966159582047093,
0.11016877280726034,
0.20458995228123625,
-0.52974873189085381,
0.14182689621614578,
-0.32238012368898367,
0.27578703119402809,
0.35484758107357856,
-0.33361997988086628,
-0.071776117619370652,
0.57586917681953886,
-0.33131024554275912,
-0.53301443499051593,
-0.042293822876218093,
-0.080906701035439274,
0.041999837688524569,
0.2342786272828386,
1.0114389281734666,
-0.15546558117233295,
0.13581961368321646,
-0.148202486980307,
-0.34845124725356996,
0.77446054568159972,
-0.41101663064216865,
-0.51540027655428899,
0.6138187981737665,
0.45176514330469769,
0.052852112023970672,
0.05693082369248028,
-0.089892743803943576,
-0.26755221269388474,
-0.98030902514978291,
0.60376215172920233,
-0.18481929793795779,
0.22265030332447625,
0.32501535218804029,
-1.0291705826201734,
0.43637931833267968,
-0.01809176891796346,
0.081762318471757259,
-0.67120572511621079,
0.011172042132723848,
0.54484672056258832,
-0.20577225797592866,
0.13511327174491597,
-0.27507020117442416,
0.010632825621352239,
0.21175592671044513,
0.0051878511134641385,
-0.25840481476714489,
0.14704096027684127,
-0.4544810576970818,
-0.28925084757992636,
0.25773186792739833,
0.20551520684261368,
-0.48871719268557395,
0.48860319343409009,
-0.26306166594463587,
-0.15140626307549904,
-1.2829843515469659,
-0.048397251549696076,
-0.47365230764394661,
0.60149358906889772,
0.2113383593146069,
-0.89835785904805099,
-0.67056414965189304,
0.073651890030710418,
-0.076852759679023649,
-0.22583811842810078,
0.25400118919855191,
0.44640234261826911,
-0.34177852648305523,
0.26627428261705377,
-0.27442409606133755,
-0.19175263090533903,
-0.11268847155699183,
-0.069289599730297219,
0.40540538471888715,
0.48926817440803805,
-0.42673975133854941,
0.21796428238326929,
-0.24999910479869891,
-0.19916331419376207,
0.61700595051703333,
-0.27133798675355786,
0.0041054572711017165,
0.14269549173424056,
0.51531594285215754,
-0.084627907494562865,
0.139042693968843,
-0.15155475354181056,
0.33104795089738753,
0.52108564945081459,
0.20734687716834574,
-0.095672849650576597,
-0.024328896175970751,
0.38593017192671819,
0.086973148424563704,
-0.21461118425654704,
0.2014150930613651,
-0.21882428847491167,
0.20554867530974094,
0.12148318573917058,
-0.0030645573644093116,
0.011907881585748353,
0.38938845915632403,
-0.10213179835299477,
0.62504897421232164,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0};
/* Append to the UNCHANGED night01_main/controller.c after defining
   static const double feedback[4368]. 61 causal inputs, no privileged state.
   The original dispatch stays available and is never patched. */
API int assist(const double*p,double*s,const double*o,double*u,int flags,int mode) {
    int status=duck_step(p,s,o,u,flags);
    if(status || s[0]!=NORMAL || !mode)return status;
    if(mode<0 || mode>18)return lockout(s,22);
    double *z=s+3300;
    int go=fabs(o[48])>.02||fabs(o[49])>.02||fabs(o[50])>.06;
    int k,bin=-1;
    double w=0., prior=z[0];
    double pitch=o[3]+.055*o[1];
    double roll=o[4]-.055*o[0];
    double risk=bound((sqrt(pitch*pitch+roll*roll)-.044)*19.,0.,1.);
    double rate=bound((fabs(o[1])-.35)*1.3,0.,1.);
    double swing=fabs(o[9]+o[18]+.012*(o[23]+o[32]));
    double phase=bound(swing*3.+fabs(o[23]+o[32])*.045,0.,1.);
    int hk=mode==1||mode==2||mode==6||mode==9||mode==12||mode==13||mode==17;
    if(go){
        if(z[1]>0.)z[0]=0.;
        z[0]+=1.;z[1]=0.;z[2]=0.;
        if(z[0]>=21.&&z[0]<=72.&&(mode>=9)){
            bin=z[0]<38.?0:(z[0]<56.?1:2);
            double gate=bound((fabs(pitch)-.055)*22.,0.,1.);
            if(mode==9||mode==10)w=.38*gate;
            if(mode==11||mode==12)w=.65*gate;
            if(mode==13||mode==14)w=.18*phase+.32*gate;
            if(mode>=15)w=.43*gate;
        }
    }else if(prior>0.){
        z[1]+=1.;
        int t=(int)z[1];
        if(t>115)return APPLIED;
        bin=t<=6?3:(t<=21?4:5);
        if(t==1)z[3]=phase;
        z[2]=.74*z[2]+.26*risk;
        double short_gain=bound((8.-t)*.5,0.,1.);
        double mid=bound((16.-t)*.25,0.,1.);
        double active=bound((rate+.65*risk+.55*z[2]),0.,1.);
        if(mode<=4) w=short_gain*(mode%2?.35:.72);
        else if(mode==5||mode==6)w=.38*mid*(.5+.5*z[3]);
        else if(mode==7||mode==8)w=.45*active*(mode==7?mid:1.);
        else if(mode<=14)return APPLIED;
        else w=.24*mid*(.45+.55*z[3])+.29*active;
        if(t>88)w*=(115.-t)/27.;
        if(t>40 && risk<.06 && rate<.06 && z[2]<.08)w=0.;
    }
    if(w<=.0001||bin<0)return APPLIED;
    z[4]+=1.;
    const double*a=feedback+bin*728;
    for(k=0;k<14;k++){
        int joint=k==2||k==3||k==11||k==12;
        if(hk&&!joint)continue;
        if(mode==16&&(k>=5&&k<=8))continue;
        if(mode==18&&k!=4&&k!=13)continue;
        double target=a[k];
        for(int j=0;j<51;j++)target+=o[j]*a[14*(j+1)+k];
        double delta=target-u[k];
        if(delta>.21)delta=.21;
        if(delta<-.21)delta=-.21;
        u[k]+=w*delta;
        double prev=o[34+k];
        if(u[k]>prev+.39)u[k]=prev+.39;
        if(u[k]<prev-.39)u[k]=prev-.39;
        if(!valid_number(u[k]))return lockout(s,11);
    }
    inside(s,u,1.);
    return APPLIED;
}

API int test0(const double*p,double*s,const double*o,double*u){return assist(p,s,o,u,HEALTH,0);}
API int test1(const double*p,double*s,const double*o,double*u){return assist(p,s,o,u,HEALTH,1);}
API int test2(const double*p,double*s,const double*o,double*u){return assist(p,s,o,u,HEALTH,2);}
API int test3(const double*p,double*s,const double*o,double*u){return assist(p,s,o,u,HEALTH,3);}
API int test4(const double*p,double*s,const double*o,double*u){return assist(p,s,o,u,HEALTH,4);}
API int test5(const double*p,double*s,const double*o,double*u){return assist(p,s,o,u,HEALTH,5);}
API int test6(const double*p,double*s,const double*o,double*u){return assist(p,s,o,u,HEALTH,6);}
API int test7(const double*p,double*s,const double*o,double*u){return assist(p,s,o,u,HEALTH,7);}
API int test8(const double*p,double*s,const double*o,double*u){return assist(p,s,o,u,HEALTH,8);}
API int test9(const double*p,double*s,const double*o,double*u){return assist(p,s,o,u,HEALTH,9);}
API int test10(const double*p,double*s,const double*o,double*u){return assist(p,s,o,u,HEALTH,10);}
API int test11(const double*p,double*s,const double*o,double*u){return assist(p,s,o,u,HEALTH,11);}
API int test12(const double*p,double*s,const double*o,double*u){return assist(p,s,o,u,HEALTH,12);}
API int test13(const double*p,double*s,const double*o,double*u){return assist(p,s,o,u,HEALTH,13);}
API int test14(const double*p,double*s,const double*o,double*u){return assist(p,s,o,u,HEALTH,14);}
API int test15(const double*p,double*s,const double*o,double*u){return assist(p,s,o,u,HEALTH,15);}
API int test16(const double*p,double*s,const double*o,double*u){return assist(p,s,o,u,HEALTH,16);}
API int test17(const double*p,double*s,const double*o,double*u){return assist(p,s,o,u,HEALTH,17);}
API int test18(const double*p,double*s,const double*o,double*u){return assist(p,s,o,u,HEALTH,18);}
/* Trial a short prediction through a shadow copy. Real guard and state
   always consume unmodified measurements. No privileged delay input. */
API int forecast_step(const double*p,double*s,const double*o,double*u,int flags,int mode) {
    if(mode<19||mode>30)return lockout(s,22);
    double *z=s+3300;
    int go=fabs(o[48])>.02||fabs(o[49])>.02||fabs(o[50])>.06;
    int probe=!go && z[0]>0. && z[1]<115. && s[0]==NORMAL;
    double b[4096],v[61],a[14];
    if(probe)memcpy(b,s,4096*sizeof(double));
    int status=duck_step(p,s,o,u,flags);
    if(status||s[0]!=NORMAL)return status;
    if(go){z[0]=1.;z[1]=0.;z[2]=0.;z[3]=0.;return APPLIED;}
    if(!probe)return APPLIED;
    double t=++z[1];
    double pitch=o[3]+.048*o[1],roll=o[4]-.048*o[0];
    double danger=bound((sqrt(pitch*pitch+roll*roll)-.027)*26.,0.,1.);
    double spin=bound((fabs(o[1])-.16)*2.,0.,1.);
    double phase=bound(fabs(o[9]+o[18]+.01*(o[23]+o[32]))*3.,0.,1.);
    double motion=bound(fabs(o[23]+o[32])*.12,0.,1.);
    double level=bound(danger+.45*spin+.25*motion,0.,1.);
    if(t<=1.)z[3]=phase;
    z[2]=.82*z[2]+.18*level;
    double k=mode%3;
    double tau=k==0?.006:(k==1?.012:.018);
    double weight=1.;
    if(mode>=22&&mode<=24)weight=.15+.85*bound(level+z[2],0.,1.);
    if(mode>=25&&mode<=27)weight=bound((17.-t)/5.,0.,1.)*(.60+.40*z[3]);
    if(mode>=28)weight=.6+.4*level;
    weight*=bound((115.-t)/20.,0.,1.);
    if(weight<=.0001)return APPLIED;
    forecast(o,tau,mode>=28?.003:0.,v);
    if(duck_step(p,b,v,a,flags)!=APPLIED||b[0]!=NORMAL)return APPLIED;
    z[4]+=1.;
    for(int j=0;j<14;j++){
        double diff=a[j]-u[j];
        if(diff>.095)diff=.095;
        if(diff<-.095)diff=-.095;
        u[j]+=weight*diff;
        double base=o[34+j];
        if(u[j]>base+.39)u[j]=base+.39;
        if(u[j]<base-.39)u[j]=base-.39;
        if(!valid_number(u[j]))return lockout(s,11);
    }
    inside(s,u,1.);
    return APPLIED;
}

API int test19(const double*p,double*s,const double*o,double*u){return forecast_step(p,s,o,u,HEALTH,19);}
API int test20(const double*p,double*s,const double*o,double*u){return forecast_step(p,s,o,u,HEALTH,20);}
API int test21(const double*p,double*s,const double*o,double*u){return forecast_step(p,s,o,u,HEALTH,21);}
API int test22(const double*p,double*s,const double*o,double*u){return forecast_step(p,s,o,u,HEALTH,22);}
API int test23(const double*p,double*s,const double*o,double*u){return forecast_step(p,s,o,u,HEALTH,23);}
API int test24(const double*p,double*s,const double*o,double*u){return forecast_step(p,s,o,u,HEALTH,24);}
API int test25(const double*p,double*s,const double*o,double*u){return forecast_step(p,s,o,u,HEALTH,25);}
API int test26(const double*p,double*s,const double*o,double*u){return forecast_step(p,s,o,u,HEALTH,26);}
API int test27(const double*p,double*s,const double*o,double*u){return forecast_step(p,s,o,u,HEALTH,27);}
API int test28(const double*p,double*s,const double*o,double*u){return forecast_step(p,s,o,u,HEALTH,28);}
API int test29(const double*p,double*s,const double*o,double*u){return forecast_step(p,s,o,u,HEALTH,29);}
API int test30(const double*p,double*s,const double*o,double*u){return forecast_step(p,s,o,u,HEALTH,30);}
