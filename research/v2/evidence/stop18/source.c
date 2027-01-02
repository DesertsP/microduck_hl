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


/* Sagittal fore/aft placement and clearance relative to the opposite sole.
 * Dimensions in mm, fitted to the *nominal kinematics*, no ground truth.
 * Reflect the right leg to a left-handed copy before comparing the two.
 * Inputs are joint deflections relative to runtime home. */
typedef struct FootB {
    double reach, down, toe, edge;
} FootB;
static FootB foot_b(const double *o, int i) {
    int j=i?9:0;
    double side=i?-1.:1.;
    double yaw=-side*o[6+j], roll=side*o[7+j]-.0873;
    double h=side*o[8+j], shin=h-side*o[9+j], sole=shin+side*o[10+j];
    double sn=sin(yaw),cs=cos(yaw), sp=sin(roll),cp=cos(roll);
    double x=-2.-22.366*cos(h)-35.54944*sin(h)+18.38193*cos(shin)-37.7638*sin(shin)
               +6.832*cos(sole)-18.21844*sin(sole);
    double z=22.366*sin(h)-35.54944*cos(h)-18.38193*sin(shin)-37.7638*cos(shin)
               -6.832*sin(sole)-18.21844*cos(sole);
    double y=31.25942*cp-sp*z;
    z=31.25942*sp+cp*z-17.5;
    double ax=o[3]*cs+side*o[4]*sn, ay=-o[3]*sn+side*o[4]*cs, az=o[5];
    double toe=ax*cos(sole)-(az*cp-ay*sp)*sin(sole);
    double edge=ay*cp+az*sp-.035*az;
    FootB r;
    r.reach=6.+cs*x-sn*y+o[3]*z;
    r.down=6.*o[3]+17.5*side*o[4]+ax*x+ay*y+az*z+27.*fabs(toe)+21.*fabs(edge);
    r.toe=toe;
    r.edge=edge;
    return r;
}
/* Interpolating coordinates. Modulate the affine gain schedule with geometry,
 * fore/aft tracking residuals, speed, support-side motion and command activity. */
static void phase_b(const double *o, double *z) {
    FootB l=foot_b(o,0), r=foot_b(o,1);
    z[0]=1.;
    z[1]=clip1((l.down-r.down)*.125,1.);
    z[2]=clip1((l.reach-r.reach)*.023,1.5);
    z[3]=clip1((l.reach+r.reach-12.)*.036,1.5);
    z[4]=clip1((l.toe+r.toe)*3.,1.5);
    z[5]=clip1((l.toe-r.toe)*3.,1.5);
    z[6]=clip1((o[9]+o[18])*2.7,1.);
    z[7]=clip1((o[37]+o[46])*2.7,1.);
    z[8]=clip1((o[37]+o[46]-o[9]-o[18])*2.4,1.5);
    z[9]=clip1((o[38]+o[47]-o[10]-o[19])*3.,1.5);
    z[10]=clip1(o[3]*10.,1.4);
    z[11]=clip1(o[4]*10.,1.4);
    z[12]=clip1(o[0]*.8,1.5);
    z[13]=clip1(o[1]*.8,1.5);
    z[14]=clip1((o[23]+o[32])*.15,1.5);
    z[15]=clip1((o[22]+o[31])*.2,1.5);
    z[16]=clip1(o[48]*5.,1.);
    z[17]=clip1(o[50]*.7,1.);
    z[18]=fabs(z[1]);
    z[19]=fabs(z[6]);
    z[20]=fabs(z[2]);
    z[21]=fabs(z[10]);
    z[22]=clip1((o[36]+o[45])*3.,1.2);
    z[23]=clip1((o[38]+o[47])*4.,1.2);
}
API void phase_batch_b(const double*o, int n, double*z) {
    for(int i=0;i<n;i++) phase_b(o+51*i,z+24*i);
}

/* Offline leg feedback coefficients, generated by v2.b.fit. */
static const double gain_b[17472]={
0.020849641,0.080228117,0.014795711,0.052633888,-0.032532687,-0.0025761472,0.010945836,-0.06280869,-0.054134749,0.017969605,0.048790929,0.016833253,0.042566615,-0.019378602,
0.024985119,-0.0077326668,-0.0028339279,-0.047350379,0.12294138,-0.047770673,0.042560353,0.0098933179,-0.011235914,-0.039209524,0.0070105557,-0.038840399,0.044575185,-0.11240503,
-0.026390495,-0.0010608415,0.032268887,-0.025484947,0.0046975369,-0.0016822673,-0.0089062312,0.032368744,0.016150444,-0.023947313,-0.0073513738,0.027834936,-0.01689984,0.004087457,
-0.21310257,-0.1126021,0.28285636,-0.83308734,0.35961876,-0.38945744,0.15031893,-0.056583859,-0.1857241,-0.24863437,0.12783913,-0.20718992,1.0240133,-0.98819941,
0.36874675,-0.41884924,-0.27052827,0.023935439,-0.13930892,0.1648671,0.2863211,0.55035305,0.17504003,0.25863426,-0.47030423,-0.33484162,-0.016541224,-0.19505391,
-0.045151696,0.93264444,0.44689134,-0.0065672632,0.15294609,0.37656981,0.41814183,-0.3616639,-0.64116746,0.015992225,-0.25441478,0.40115687,-1.1062666,-0.71772573,
-0.10318268,-0.1088759,-0.10960509,0.2866572,0.0022257872,0.056500233,0.010285396,-0.1910652,0.0062904997,0.11828876,0.049132918,-0.03040188,0.053831856,0.25274322,
-0.11573026,-0.3700901,0.14898793,0.083443064,-0.10518206,0.10455108,0.028850423,0.017268063,0.010441519,-0.01438517,0.079173497,-0.049689421,-0.029228905,0.2186184,
-0.2179462,0.034696971,0.13222015,-0.16036595,-0.19121879,-0.048505844,-0.047979386,-0.12524047,-0.030611333,-0.19401508,0.084834927,0.18900431,0.13835384,-0.16134642,
0.23168619,-0.030673501,-0.13057756,0.0065288175,0.316665,-0.031972938,0.067416113,0.18221108,0.098836207,0.15710914,-0.15626997,-0.3101699,0.1050956,0.0092721313,
-0.15814366,-0.012269335,-0.075333262,-0.019598451,-0.52465085,-0.069524312,-0.09066975,-0.11442878,-0.060914786,-0.062897011,0.1237596,0.22534976,-0.026923876,0.065315286,
-0.13331538,-0.031860498,-0.20445755,0.29882692,-0.53003553,0.22082218,-0.2019256,-0.040825819,0.01055426,0.14939592,0.040911632,0.24007106,-0.28726675,0.48522615,
0.017915151,0.036472,0.10294794,-0.084368558,0.23457835,-0.058761586,0.039420046,0.050857579,-0.0037321695,-0.047441162,-0.019536534,-0.095869673,0.25380701,-0.2223091,
-0.011325939,-0.0062362542,0.0088018595,-0.052190245,-0.030954575,-0.0081028732,0.017268856,0.15335851,0.02983792,-0.038101289,-0.022716061,0.045599645,-0.045451092,0.016791373,
-0.020337549,-0.016602716,-0.061068929,-0.095918985,-0.011101954,0.073201982,-0.061578314,0.083237327,-0.32736003,0.043136888,0.013035863,-0.16262154,-0.073121615,0.08130782,
0.065012276,0.037325099,-0.032112034,0.076397041,0.022628836,-0.0090332051,-0.023439766,-0.077901743,0.016026797,-0.095639987,-0.0035447097,-0.057706944,0.081079083,-0.021294185,
-0.054337286,0.10266017,0.0773404,-0.087136919,0.1644088,0.057318752,-0.21502066,0.11882115,-0.010608972,-0.071325852,-0.28962245,-0.012569933,0.031921471,-0.15510063,
-0.077600963,-0.024670942,0.14346384,-0.028473606,-0.040508403,0.050308646,-0.068368044,0.12387841,0.13902313,-0.1278629,-0.088162089,0.040072273,-0.24846084,-0.12232093,
0.096102317,-0.018072512,-0.28302551,0.03695526,-0.20622859,0.061440996,-0.062668822,-0.062292868,-0.023617654,0.14813459,-0.02887299,0.082128738,0.04482285,0.2478337,
-0.020282463,0.043257455,0.23089784,-0.046349743,0.15393131,0.027810604,0.11796617,0.11615811,0.0691856,-0.087642292,-0.084004976,-0.15359829,-0.025498949,-0.46899868,
-0.0034383679,-0.0020508989,-0.0068293149,0.0033081866,-0.0028032585,0.0027326979,0.0018493324,-0.0044628564,-0.00096564672,0.0043333308,-0.00066058868,0.001500662,0.000358484,0.0074977125,
-0.0050544645,-0.001448918,-0.00052276246,0.00013418703,-0.0040749226,-0.002297318,0.0034244661,-0.0024059126,-0.013125693,0.0029209569,0.010429975,0.0059831162,-4.0765809e-05,0.003302712,
0.0001106315,0.0016754329,0.0062222019,0.0032401464,0.0054727501,-0.0042964593,-0.00049195991,0.00096226456,0.0034177008,-0.0088049198,-0.0020849137,0.0069074896,0.0029690223,-0.025581125,
-0.0049271651,0.0048836242,-0.0061861148,-0.01170935,-0.0054400136,0.0054492293,-0.0015004361,-0.0031293987,-0.003199332,0.00691037,0.00060504895,-0.001497631,-0.0040034546,0.019005497,
-0.0042155441,-0.0011466627,0.0033344187,0.00092186991,-0.014537214,0.005270409,0.0046500619,0.0022803263,-0.00051297862,0.0026988173,-0.0026818146,-0.0026562332,0.0052289955,-0.0032204426,
-0.0020367313,-0.0026474587,-0.0051405094,0.014763571,-0.045939925,0.0098993929,-0.0022319146,0.0037335508,-0.00090434902,0.012091331,0.00010173563,0.0095019802,-0.014121521,0.030978039,
0.0020950206,0.00031261471,0.0065326575,0.00028250559,0.01229622,-0.0052310846,-0.0052538641,0.0011153739,-0.00011660597,-0.0028870283,0.0019913279,-0.0016113348,0.0050169133,-0.0086205501,
-0.0055643528,0.0032667681,0.01067349,-0.0071668821,0.0027369229,0.002598249,-0.0023970821,0.0029966009,0.0036323498,-0.0067265304,-0.0012237687,0.0075912928,-0.0085057803,0.0012570903,
0.0027577473,-0.002686641,-0.0061899221,0.0068023069,-0.0054478332,-0.00038929425,-0.0017614555,0.0024006734,-0.0038849661,-0.0016014241,-0.00030683488,0.0036797834,0.0033191106,-0.001130166,
0.012615266,0.003300594,-0.0042737409,-0.0033127062,0.012316034,-0.0013226585,0.006421215,-0.00046118072,0.0025200892,-0.0055442088,-0.006392269,-0.012825816,-0.0034670136,-0.0096718248,
0.003861417,0.020186839,0.0042199115,0.0094032854,-0.012449009,-0.0050180915,-2.7719488e-05,-0.0040629291,-0.0013601908,0.0062469429,-0.008311437,0.007576852,0.0055608267,-0.0040672836,
-0.0064123698,0.0026244163,0.011495476,0.0024372094,-0.020800097,0.00757862,-0.004715613,-0.0026186396,-0.0013438326,-0.00042105021,-0.00092328554,0.0066065978,0.00072154094,-0.0019456146,
0.006144101,0.0016966406,0.00092506044,-0.0085359852,0.016025506,-0.0045454084,0.0020738465,0.0021739525,-0.005498972,-0.0052412792,0.0015704663,-0.0099800002,-0.0085617681,-0.005075963,
-0.00047486547,0.0011588057,-0.0051180317,0.003232916,-0.0015978095,0.00035997008,0.0028497647,-0.0037543558,-0.0025822537,-0.0024847413,-0.0013368094,-0.00017448309,-0.00020772615,-0.017525962,
0.36910179,-0.076805184,-0.10603312,0.0095949349,-0.0059845154,-0.13075983,0.038688675,0.045257558,0.051169311,0.032383645,0.047718467,-0.041166604,0.015725779,-0.040008598,
-0.098115384,0.0030392655,-0.067936013,-0.23551925,0.019249721,0.031171146,0.096718817,0.047603655,-0.0061650851,-0.055813363,-0.092530773,-0.159919,-0.29031311,0.0074642588,
0.0074959879,0.013887238,0.207153,0.11129791,-0.13219029,0.095773014,-0.075307936,-0.13655443,0.0016385809,-0.017818176,-0.030987691,0.065025861,-0.043325018,-0.084104025,
-0.012052855,0.080911616,0.14101583,0.26808459,0.23253758,-0.094278523,0.011109306,-0.00045303387,0.030467021,-0.097605437,-0.091867465,0.016669714,0.087257157,0.043778776,
-0.011289178,0.077379332,0.11442206,0.051593889,0.27639903,0.019459022,-0.0076252177,0.067301437,0.047980136,-0.026477749,0.026991007,0.054376367,0.027223728,0.023701855,
-0.057203851,0.046487156,0.080317368,0.083249089,0.006533964,0.25725576,0.029201808,-0.022812856,0.026079655,0.032946256,0.0099780719,0.0064132462,0.087708227,0.039412446,
-0.0024938347,-0.058991143,-0.099408551,-0.2204193,-0.07473652,0.099324857,0.31937743,-0.023616477,0.013479262,0.023355462,0.019354114,0.016037151,-0.18902361,0.027785581,
-0.0087650428,0.0027352165,0.065135646,-0.0028013259,0.052753413,-0.028593676,0.021720971,0.37853135,0.0047610689,-0.017394,-0.01686227,0.10642,-0.079472589,-0.0039618805,
-0.097628537,0.0022552876,0.18565127,-0.28315886,0.066140962,0.10263554,-0.039722145,-0.036901687,0.4206137,-0.035488393,0.091815899,0.00971084,-0.26128364,0.080495716,
-0.057255679,-0.012317798,0.060628663,-0.19973364,-0.084048272,0.082973466,-0.062938695,-0.019662198,0.029035996,0.29804425,0.018165318,0.059884627,-0.10670588,-0.075083418,
0.092570927,-0.12739518,0.0050063457,-0.18190416,0.11228631,0.032741737,-0.03982862,0.015329193,0.037510234,-0.084631446,0.12028412,-0.11192629,-0.1077771,-4.0532085e-05,
0.010839743,-0.046306473,0.14463523,0.067981481,-0.036336689,-0.10856147,0.12831593,-0.10306797,0.0024348401,0.017424644,0.03486956,0.36606635,0.32198674,-0.20628005,
-0.030084207,-0.11916401,-0.0098873305,0.069162202,-0.0083559894,0.056834413,0.00080569244,-0.0090152282,0.0050165491,0.02349073,0.061262825,0.12700806,0.27961425,0.097530894,
0.082931903,-0.013095625,-0.097829293,-0.06246951,0.0008995386,-0.02938484,-0.025523793,0.0632238,0.0011597878,-0.014832555,0.026158815,0.032467612,-0.09146666,0.28952978,
-0.62948219,0.013453779,0.32133911,0.72481959,-0.37425375,0.17531479,-0.27287555,0.13987596,0.0049343776,0.1441605,-0.035025476,-0.059154312,0.59373503,0.66430863,
-0.32486338,-0.18886506,0.36853139,-0.75300679,-0.19479462,0.060400293,0.071648717,0.19893822,0.32742371,-0.62600073,-0.013940881,-0.0016252442,-0.34385645,-0.42949615,
0.0241364,-0.0042689512,-0.040084765,0.012600739,-0.010845875,0.013972015,0.013191628,-0.027415101,0.0031951905,0.017774696,-0.0040461684,-0.051848491,0.044471873,-0.0039778512,
-0.053743987,0.91549172,0.45414547,0.0051224769,0.032077537,0.2707667,0.39538429,-0.38012937,-0.59868944,0.028056891,-0.20158043,0.44867809,-1.1032987,-0.63874438,
-0.0014385556,0.0099200618,-0.012104646,0.005361623,-0.00043180102,0.00071980925,0.0015922992,0.0090409924,-0.0031384595,0.00059145493,-0.0098372718,0.003672301,0.012361221,-0.0058307018,
-0.0080311806,-0.0038076573,0.0037624117,-0.015217451,0.00095944082,0.0017024351,-0.0032679487,-0.0057219352,-0.0025182869,-0.00084068626,-0.00047177841,0.015826757,-0.017208481,0.0045625355,
0.0014511123,-0.0032651556,0.00034207138,-0.0042488638,0.0022402432,0.0048208236,-0.0060675564,0.0016260365,-7.7182224e-05,0.0011505106,-0.001773846,0.0022676889,0.0027476401,0.00072353125,
-0.097672372,0.032579732,0.3587226,-0.072870776,-0.021910925,0.0052929345,0.024955963,-0.18582868,0.0065100104,-0.11601278,0.025083306,0.33122449,-0.12870475,-0.038612733,
0.11345712,-0.10096349,-0.087480688,-0.23199807,-0.13657058,0.047975503,-0.031956688,0.0092048512,0.0076039665,-0.002144701,0.065844747,0.084246327,0.1148564,0.096995317,
0.05650221,-0.25798146,-0.52880224,0.38702179,-0.29194882,0.27981846,0.21172459,0.68208909,-0.23806794,0.50783694,-0.45421514,-0.70672353,0.18183644,-0.40902086,
-0.018026107,-0.033219567,0.052005264,-0.0065748092,-0.012009631,-0.011738369,-0.031492928,-0.037451626,0.0096676339,-0.034876666,0.049992514,-0.010074467,0.089065435,0.048210771,
-0.11159673,-0.025386961,0.022340205,0.098129193,-0.14887335,0.0073611215,-0.039706247,-0.033018154,-0.028793727,0.065306312,0.11116267,-0.06744192,0.0062786874,-0.050136625,
-0.029681849,-0.010009965,0.10121259,-0.07483961,0.046362689,-0.019580982,0.017059878,-0.062833931,-0.010414922,-0.046389846,0.0058702377,0.034413258,-0.048989401,-0.0045369156,
0.028238451,-0.034017903,0.012344029,0.078747513,-0.0039447329,-0.0012152208,-0.00425015,0.033237983,0.011636865,-0.018202916,-0.0046507341,0.012415867,0.059952829,-0.0030765372,
-0.040699046,0.042534449,-0.042550318,-0.024657445,0.055564305,-0.025588521,0.01154214,-0.057286192,-0.018558896,-0.038736587,-0.021862017,0.025665898,-0.061912105,-0.048980221,
0.023629058,0.013215866,-0.039564744,0.044760341,-0.005529738,-0.0064942916,0.017489624,0.021376523,0.0039737793,0.0060927186,0.0032337546,-0.05651866,0.013440708,-0.0027863297,
-0.029898815,-0.023227469,0.021583174,-0.084071508,0.021900185,0.031300654,-0.029741227,-0.03088783,0.01389143,0.0025088325,0.011071409,0.0056906818,-0.062548831,-0.035833016,
0.029897423,0.0051506986,0.014100913,-0.00011220554,-0.026087101,0.0021278986,0.00032031102,0.031142852,0.0048560293,0.0097908531,-0.019934681,-0.033626331,-0.0059984919,0.011264975,
-0.026426291,-0.027608365,0.025350388,-0.028259952,0.025137153,-0.030837516,0.012951827,-0.10646503,-0.0025966777,0.0081323051,0.029441115,0.1044458,-0.031357563,-0.0019136562,
-0.02040202,-0.034463224,-0.024025967,-0.18610585,-0.014110531,-0.0085335256,0.019440092,-0.10679197,-0.0019848838,-0.0041529568,0.0068902833,-0.0256465,-0.075148882,-0.019473767,
0.019982926,-0.096221266,-0.0067225012,0.010215025,-0.048923656,-0.0065499687,-0.028100381,0.025836644,0.030066106,0.056561544,-0.049081441,-0.039076472,0.069283366,0.05412511,
0.062693222,-0.019607361,-0.05559236,-0.00058661042,-0.018876447,-0.0085975235,0.0084836696,0.017018732,-0.0083166835,0.028183944,-0.037321403,-0.11407106,0.034911307,-0.021224132,
0.028614736,-0.00088573346,0.0081480959,0.034011585,-0.0048509824,-0.014456367,0.022561993,0.018809149,-0.0037742343,0.00495091,0.022765968,-0.032543731,-0.047921157,0.0069493113,
0.052618552,-0.010942429,-0.054484347,0.0070503063,0.01801281,0.01179586,0.012947397,-0.0085048919,-0.0097799806,0.026031471,-0.052529667,0.0081360043,0.043121493,-0.047684299,
0.0023671064,-0.00069932214,-0.0093741624,-0.0011040416,0.00042485269,-0.0010223102,0.00092550102,0.0056336348,-0.00066699381,-0.0018746516,-0.00093596487,-0.0089646583,0.00089334421,0.00053585228,
-0.0057037601,0.0098657341,0.0039782285,0.00035279054,-0.0012032987,-0.00055114248,-0.0022258209,-0.004048861,-0.0019994517,0.0013008886,0.00046395721,0.0063080124,-0.00034507649,0.0027744028,
0.0012506391,-0.0017526621,0.0037405422,-0.00085675028,0.0049660994,0.0022600209,-2.7753747e-05,-0.00074652569,5.8493123e-05,-0.0019058813,0.00036089896,0.0017186754,0.0014604534,-0.0023686168,
-0.001538451,0.0010831128,-0.0027133837,0.003246864,-0.0042934155,-0.000180488,-0.001086882,-0.00064851437,0.00064831252,0.0020205353,0.00015958124,-0.0032936874,0.0024054681,0.0039095596,
0.00036124873,0.0017568736,0.0014314961,0.0033270392,0.0035100423,-0.0011323589,0.0001041852,0.00084684133,0.00060437374,0.0018595256,-0.0021634864,-0.00047911184,0.00043746737,0.00070665659,
-0.0030720181,0.00050020849,-0.001831472,0.0026285984,0.0009815557,-0.00044931793,0.00088241019,0.00024190762,-5.1347808e-05,-0.0014530048,0.0010238068,-0.0035173296,0.00043393655,0.00057731123,
-0.00054119212,-0.0013938104,-0.008648923,0.003334033,0.0007484252,0.0010755056,0.00090280659,0.0010154503,-0.0016343519,-0.00014968637,-0.0025828198,0.00053359034,0.0030211979,0.0010237402,
0.0015932658,-0.0011354814,0.0005894906,-0.0030003598,7.0200602e-06,0.0019677609,-0.0017126835,-0.00033102481,0.00022522188,-0.00013171877,0.001587022,-0.00464547,0.0010435033,0.0007784971,
3.4358301e-05,-0.004620253,-0.0059359566,0.001753472,-0.00078779954,-0.0014947698,-7.773905e-05,0.0021187362,-0.00079485831,0.0025083572,-0.0023006643,0.00189228,-0.0017011946,0.00030224074,
0.0004945991,0.0016744798,0.0058188987,-0.0043716957,-0.0017047846,-0.00129266,0.0012050891,-0.0035815039,-0.0008767969,-0.0038199383,-0.0020962353,0.0053402361,-0.0065295361,-0.0036558255,
-0.0017148174,-0.0056023067,-0.010849039,-0.011802358,-0.001285533,0.0022445791,-0.00023335559,0.0042917651,-0.0010280963,0.0019965893,-0.0081450432,-0.0029692847,-0.0051544625,0.00063716358,
0.0031300517,-0.0019288777,-0.0033104929,0.00098506707,0.0036814109,-0.0008508653,-0.00013065926,0.0047572216,0.00038128092,-0.0008268855,0.0017521063,-0.0040770552,0.0044054311,-0.004408224,
-0.0017350876,-0.0012358149,0.0013659806,-0.0041321226,-0.0024875446,0.0014628922,-0.0011876165,-0.00016426974,0.00062332412,0.00015222874,0.00042050814,0.0068889635,0.00045571222,0.0061167239,
-0.001676565,-0.001291035,0.0048565504,-0.0019800491,-3.5757585e-05,0.0014457793,0.0011618114,-0.0017380911,0.00097514133,-0.0008560187,0.0030870095,-0.0012106856,-0.0025573831,-0.0034916465,
0.009053615,0.020870758,0.054252356,0.048014767,-0.018382988,0.016465058,-0.0067736935,0.0056403686,-0.006099173,0.019676298,-0.013974768,0.064042815,-0.044740461,0.017674988,
-0.023143076,-0.060948281,0.0032458792,0.0074922686,0.014139977,-0.025704177,-0.0041922358,0.00053886783,-0.0031410294,0.042950985,0.041602448,-0.012905738,0.0055243405,0.040863274,
0.027898825,0.00026352581,0.002908567,0.017766508,-0.013295337,-0.006593546,0.030097724,0.0023914503,-0.0052583111,0.012453352,-0.011182669,-0.0423505,-0.042618278,-0.0070790196,
0.0045751016,-0.0095248474,0.0058269926,-0.010455039,0.016223266,-0.0071085272,0.0096031009,-0.002061907,0.0050748716,-0.0022446907,-0.011471578,0.0011014737,-0.020586484,-0.025477937,
-0.0054407639,-0.037873365,-0.022062401,-0.039293633,0.027686096,0.0039457226,-0.010796127,0.013098232,-0.010576995,0.0013046497,0.030383713,-0.033426491,-0.0030943773,-0.015487817,
-0.00055554977,0.025030285,0.021372463,-0.043957742,0.033864595,0.005991572,-0.017709477,-0.025451587,-0.01002797,-0.005087417,-0.0044861883,0.029883573,-0.048544991,0.042284926,
-0.032783452,0.024407785,0.013891404,-0.048930131,-0.0041177763,0.0008385453,0.0014032572,0.048332171,-0.0028104219,0.0060236977,-0.015714321,0.0083324692,-0.020156619,-0.0095491702,
-0.045738012,-0.0018353482,-0.0070874564,0.020569818,-0.032912649,0.016520435,-0.018770017,-0.026411929,0.013218814,-0.00040676103,0.026527438,0.020584244,0.039666599,0.036675688,
-0.084880157,0.10152145,-0.029479041,-0.022329802,-0.041232163,-0.0035432351,-0.023904279,0.018982229,0.027439476,-0.021886387,0.0060376072,0.024330936,0.0069417047,0.031260668,
-0.046169187,-0.0043864087,-0.010842546,-0.017667229,0.00057906448,0.013693049,-0.017923277,-0.042471071,0.0093739904,-0.0098180574,0.04002426,-0.037129572,0.0015171729,0.070288477,
0.020246446,-0.034715175,-0.070972257,0.050721021,-0.056547147,-0.019316886,-0.007090264,0.047422852,0.024112455,0.038668021,0.022923007,-0.062294174,0.054100748,-0.016407884,
-0.0083998273,0.0006121897,0.060622234,-0.035997142,0.032315189,-0.0039698807,-0.0067139357,-0.028349693,0.0055810055,-0.020391207,0.026810876,0.018307155,-0.05763308,-0.012758031,
0.0020992977,0.0015713791,0.012132056,0.018888226,-0.010656467,-0.0055261044,0.0053984537,0.0079268537,-0.0047975489,0.015210058,0.010300798,-0.026416098,-0.020796902,0.0085113476,
-0.0058396138,-0.012493482,0.018090665,0.0065265553,-0.0012306426,-0.0042689856,0.0044951255,0.002982814,-0.012850161,-0.0095641025,-0.0083115015,0.062835514,0.0052375849,-0.030914992,
0.010379417,-0.0044539901,-0.051915302,-0.12783795,0.027756805,-0.019845429,0.010745497,0.064059028,0.007412842,0.0096902065,-0.0056753222,-0.017955645,-0.081547561,-0.0051348435,
-0.044395497,-0.22778629,-0.30906327,-0.17710426,0.15583224,-0.060105665,0.073948396,-0.11060205,-0.019051508,0.060544,0.059332437,-0.044920902,-0.03186835,-0.14222228,
-0.0085894408,-0.008842463,-0.0017821973,0.014482841,0.0023662499,-0.010847902,0.007233294,-0.0064412191,-0.00068361729,-0.0016757397,0.0088932798,0.0039369823,-0.0046994652,-0.0015476764,
0.05923068,-0.22967599,-0.52146758,0.39336068,-0.27436731,0.27916192,0.20247912,0.66863954,-0.24758993,0.50273785,-0.44255057,-0.70358513,0.17529294,-0.40796714,
0.00042740507,0.0018369102,-0.0022892608,0.0022226483,0.020282521,-0.013171304,0.0076249467,-0.0031606523,0.0013072738,-0.0058177717,0.001431278,0.011300409,0.0082058443,-0.014955325,
-0.0050697936,0.00088388742,-0.0016543899,-0.013348501,0.0051936209,-0.011412912,0.0025893289,-0.019163806,0.0027518497,-0.0035774777,-0.0044159234,0.010126465,-0.028257877,-0.0031155646,
0.0012410305,-0.0014551754,-0.0025578836,0.0010556551,0.0040316499,0.0025368358,-0.0027331752,0.0043428131,-0.0031917641,-0.0075184724,-0.0048653694,0.0025331346,0.0047503575,-0.004934503,
0.469734,-0.063927085,0.021314995,-0.053181335,-0.12031602,-0.012775265,0.13329719,0.41561385,-0.090715879,0.14843161,-0.01742884,0.050990617,-0.062024623,-0.065687042,
0.42023493,0.085320362,0.26503563,0.072264836,-0.32337146,0.27900702,0.046007338,0.5179097,-0.0014602119,0.16961823,-0.19305935,-0.032535399,0.064632719,-0.062662089,
1.0679729,0.37097326,-0.31576529,-0.23084515,0.033111817,0.3932906,0.31344573,2.0819469,-0.095647982,0.34066062,-0.035597856,0.056019427,0.64200714,0.13050549,
0.036971632,-0.019953575,0.068888619,-0.097841925,0.013068424,0.031784632,0.008512305,-0.022031862,0.0016638433,0.019892617,-0.0039400278,0.043603565,-0.13907719,0.047809818,
-0.21516747,0.13303232,-0.084711594,0.12554432,0.10494211,0.0083292139,0.011027145,-0.14116465,-0.035573226,-0.067224347,0.071065304,-0.07383758,0.1325442,-0.10880791,
0.065062191,0.019557573,0.026643937,-0.11702057,0.057706939,0.0021960522,-0.0096949866,0.052195772,-0.019724338,-0.044738156,0.014855078,-0.028585873,-0.014562699,-0.067034374,
0.054595789,0.01582166,0.013022858,0.041990936,0.029949733,-0.016407845,0.033023161,0.036803402,0.00035502818,0.0220439,-0.036306112,-0.021048235,0.092455255,-0.07460056,
0.0050205075,-0.039961404,0.027199035,-0.037016139,0.026378225,-0.011531075,0.014418311,0.009246726,-0.00082262949,-0.0054466786,0.030079655,0.071678256,0.011709754,0.044947531,
0.00016656104,-0.019799602,0.0059258453,0.089105248,-0.069731043,0.0059547502,-0.0062893342,0.051971407,-0.027508442,0.016745532,-0.013864495,-0.0089431416,0.027098626,-0.004753153,
-0.076136344,0.013422032,0.028452766,-0.0045215979,-0.016047758,0.0012636224,-0.031184481,-0.029045295,-0.0029909198,0.029005612,-0.0063294533,0.03638041,-0.061160271,-0.0027222735,
0.0083730046,0.0030922185,0.010956809,-0.010925533,-0.035991417,0.022680294,0.016100755,0.038672283,-0.012280495,0.0070209049,-0.01128795,-0.0048882153,-0.038371936,0.02145613,
-0.0088352259,-0.038235596,-0.010087838,0.042748395,-0.063170495,-0.0056108087,-0.017985342,0.18121557,-0.0055446494,0.034728963,-0.0068167185,-0.018385389,0.033002189,0.11457368,
-0.0073954311,0.028493898,0.11594893,0.094314173,-0.075368085,-0.014047277,-0.036036568,-0.011518022,0.00025501028,0.0013449188,0.093995592,0.088785064,0.10968777,-0.067109809,
-0.014985672,0.016248058,0.12037323,0.0018814504,0.087682988,0.052551756,-0.034751322,-0.024632455,-0.021148661,0.11974313,0.0020859506,0.053290087,-0.0087625015,0.0035608733,
-0.025755196,0.030860582,0.014662901,0.096174889,-0.055904419,0.012983967,-0.032735457,0.014108695,0.0051355148,0.014645689,-0.02561528,-0.062724612,0.11320655,-0.018596258,
-0.015425655,0.039419494,0.024278907,-0.083408292,0.11021313,-0.047015815,0.023375367,-0.051390731,0.0040833575,-0.083537743,0.0027161759,0.013854176,-0.042297326,-0.09375675,
-0.0044054544,-0.023294929,-0.036360951,0.079997183,-0.046222411,-0.0071956633,-0.036366873,0.0037304096,-0.019798091,0.047186422,0.024836053,-0.04766356,0.041127729,-0.0085278345,
0.0077632621,-0.0013721283,0.00077386975,-0.0085418934,0.0032524459,-0.0024478673,0.0026174755,0.0065043853,0.0018233562,0.00088620174,-0.00057266776,-0.00052504451,-0.0090472319,0.00031757236,
-0.011351096,0.0070863587,-0.0012641878,0.0033449103,-0.0021480187,-0.0012365823,0.0014005397,-0.0094113522,-0.0007557923,0.0039387422,0.0028122664,0.0017590307,0.0024875637,-0.0037411806,
0.0037240462,0.00030380699,-0.0034516315,-0.0029657401,-0.00028869117,0.0019714829,-0.00023873798,0.0010558606,0.00018463489,0.0010555248,-0.0025962713,-0.0031703065,-0.00035629545,-0.00050911435,
0.0041446741,-0.00057154171,0.0014214999,0.00035872378,-0.0035823707,0.0025420239,0.0018021687,0.0015258221,-0.00037434838,0.0016715334,-0.0018665298,0.00099209875,0.0012572991,-0.00061035601,
0.0013704054,0.0012608921,-0.0018017909,-0.0021165988,0.0017391411,0.0012758802,-0.00088271688,0.0011101436,-0.00030952904,0.00073736257,-0.0015039249,-0.0033588459,0.0028393681,-0.0013848069,
0.00086945784,-0.0023329175,-0.012550098,0.006924339,-0.0060511522,0.0064445011,0.001936585,0.0095448147,-2.0398864e-05,0.004761395,0.0017058871,-0.010870372,0.01045745,-0.00082570801,
-0.0048309148,0.00021859688,0.0091485118,-0.0069874341,-0.0022788372,-0.0022547781,-0.0015353858,-0.00041276038,0.0021065516,0.0023795381,0.0010536191,0.0055184497,-0.0038667493,0.00011857392,
0.0031724462,0.0028915926,0.0002115085,-0.0022767412,-0.0020149614,0.0031360165,0.00081990788,0.0020535844,0.00069014791,0.00086010688,-0.0032114131,0.00057990552,-0.0011479204,0.00033193085,
-0.0040184593,-0.0001372414,-0.0052944677,-0.0040606331,0.0035922987,-0.0023539266,-0.0025682802,0.0004436221,-0.0019727902,0.0010839156,-9.5380858e-05,-0.0063659409,-0.0097007352,0.00086925416,
0.00062925578,5.1424831e-05,0.0026518783,0.00022517869,-0.0060724592,-0.001472628,-0.0046427332,-0.0053741369,-6.4895737e-05,0.0011830459,0.0057953313,-0.0020147314,-0.0040220804,-0.0060751632,
-0.0024741794,-0.0035270559,-0.00056959021,-0.0018330701,0.0031880028,0.001466789,0.00088607131,-0.0038608138,0.00091846066,0.0038736155,-0.0034793522,-0.0016669321,-0.0071016351,-0.0044727102,
0.00032582766,-0.00040270508,-0.0040908298,0.0020273134,0.00052067069,0.0015591023,-0.0016074401,0.0048062741,-0.0001805047,-0.00032575785,-0.0003203782,-0.0018744688,0.0026564685,-0.0016084289,
-0.002262512,0.0017315464,-0.0041416363,-0.0054016153,-0.0027888253,-5.9865169e-05,-0.0015609566,-0.00081464601,-0.0015722591,0.0015419454,-0.00067208505,-0.0036031313,-0.0047778586,-0.001143459,
0.00025519962,0.0028855161,-0.0004767494,-0.0018735112,-0.00071309905,0.00043433084,-0.0012114783,-0.0021313882,0.0011525305,0.0003758826,-0.00080586424,0.00021097935,4.9812805e-05,-0.0013635133,
0.080955248,-0.013559177,-0.0020573669,-0.035602699,0.033213925,-0.0515117,0.02681179,0.065233724,-0.0048492227,-0.016983092,-0.0023902283,-0.039488896,0.012051784,-0.029287918,
-0.052688426,0.019011411,-0.019115586,-0.048828504,0.022017919,-0.012329878,-0.01997307,-0.13471768,0.032268808,-0.026263415,-0.0048729769,0.070916844,0.073477473,-0.044036542,
0.0077407571,0.014490137,-0.042661896,0.0081366437,0.074420485,-0.028098103,0.0059822988,-0.061315675,-0.015991526,-0.0094906123,-0.0046732719,-0.028162458,-0.083699808,-0.024989986,
-0.0057060295,-0.017719745,-0.028234723,-0.0074703692,0.047326868,-0.025422122,0.027272311,-0.037314291,-0.030288327,-0.0068209192,-0.022938764,-0.044126009,-0.08373809,-0.03204632,
-0.024514153,0.015868236,-0.016574089,0.014932198,0.012017176,0.0022504045,-0.010788231,0.0031637982,-0.010746645,0.0090124642,-0.0057584531,-0.037588941,-0.025195135,0.016904034,
0.069771443,-0.00038371345,0.033366863,0.0083977519,-0.038997314,-0.00029530649,0.023729628,0.042318245,0.0021354505,0.007275879,-0.0068349559,0.057903448,0.071956416,-0.028405611,
-0.01642457,-0.0173348,-0.12557607,-0.019036957,0.021964172,-0.034407584,-0.02630338,0.0031795923,-0.0033524873,-0.042459463,-0.0097320945,-0.079554715,-0.036423139,0.0006480414,
0.010804631,0.047448432,-0.016355451,-0.019147667,-0.0085485006,-0.0011115452,-0.0055907486,-0.012829587,0.010837159,0.0084336851,-0.0073737301,0.019155811,-0.035313348,0.034447877,
0.093206347,0.0060132884,0.073541231,-0.019663906,0.066446125,0.0017806737,0.0062367669,0.063486202,0.0069422322,-0.08877605,-0.018036216,0.0038375152,0.072606751,-0.0075749415,
-0.046722652,0.0027150506,0.028960917,0.01122676,0.090476345,0.022414513,0.0044275875,-0.0033867216,0.012096468,-0.044032541,0.013455155,-0.016241457,-0.033695475,0.0036006183,
0.08280075,-0.041016736,-0.10846945,-0.042557232,0.028467277,-0.0013072674,0.0096831518,0.089094376,-0.018774421,0.040374027,0.0064128694,-0.025297386,0.0077908633,-0.022174072,
-0.046547222,0.068988217,-0.021422521,0.03480633,0.0043246913,0.0030838908,0.0071856939,-0.03198543,-0.00027261076,-0.025680945,-0.025103599,-0.01592083,-0.076020817,-0.047129138,
-0.021899942,0.036393383,0.02197377,0.038282616,0.022572016,-0.019121767,0.0078110722,-0.014945033,0.0074329555,-0.025144769,0.0065270143,0.00097410725,0.027055834,-0.017937193,
-0.019464819,0.0059281425,0.0079973215,0.072130601,0.037734236,-0.0090375882,-0.013921343,-0.035547498,0.01942047,0.030318503,-0.0052594936,-0.0056971013,0.058505701,0.029207143,
0.03133185,0.0050158559,0.018465754,0.040471223,0.011276766,0.0075977247,-0.0075278118,0.077527757,0.021189272,-0.026423739,-0.0022934301,-0.025456133,0.034884971,-0.019218854,
-0.095237005,-0.2081143,0.20220401,-0.13744851,-0.15186449,0.0025967808,-0.12521595,-0.088997365,-0.0083832871,0.048106763,0.057897302,-0.040125857,0.13817106,0.81175301,
-0.0011129553,0.0032319052,0.00068054679,-0.0088884343,-0.00091989091,0.001128067,-0.00017500624,-0.0029830823,0.0030694568,0.0020719889,-0.00091005147,0.0038013482,-0.0068022858,0.0086807004,
1.0383615,0.36783706,-0.30518198,-0.2312581,0.036936893,0.38120641,0.3115396,2.0322112,-0.08941735,0.33065408,-0.031702552,0.071896948,0.63027044,0.14261896,
-0.0042011126,0.0058184451,-0.0091205781,0.010001391,0.0022157444,-0.0015551167,0.0005450637,-0.0014504982,0.005908376,-0.0049463003,0.0091250566,-0.0070846443,0.0039746708,-0.007959401,
-0.0057208808,0.013919897,-0.0040578384,0.0096626642,0.0034051327,-0.0065195875,-0.0034342878,0.004885056,0.0005761194,-6.5660443e-05,-0.0052140633,-0.0023969372,0.01514688,-0.003961116,
0.0028584282,0.0016419189,0.0085124957,0.003357145,5.8594851e-05,0.0031250076,0.0049702783,-0.0033004034,0.0021242563,0.001297225,-0.0071842274,0.0012424012,0.0058835905,0.00077915288,
0.025367703,-0.068210171,-0.15312041,-0.061481228,-0.033803523,0.15153363,-0.049430898,0.082812029,-0.013409251,0.042848927,0.11041895,-0.062813969,0.21069881,0.084718829,
0.14253374,-0.020928644,0.075564451,-0.00087967884,-0.069684415,0.13374172,0.040769758,0.12677991,-0.039047195,0.071533229,0.046653454,0.015663063,-0.00398116,-0.015981331,
0.11730002,0.11378925,0.42118597,-0.27718225,0.0037126784,0.058329292,0.26697781,0.1910527,0.033862606,0.27884273,-0.21707662,0.22793785,-0.27587384,-0.50998883,
0.022182056,-0.022993249,-0.02482333,0.046477525,0.079582601,-0.052967731,0.033266781,-0.037731348,0.00069078798,-0.064379385,0.0046748663,-0.0038156141,-0.023523331,0.0025172508,
0.031524402,-0.016442253,-0.019064339,0.073560971,0.034796819,-0.042463798,0.079566639,-0.037379959,0.015707039,-0.014210941,0.012778511,-0.047165519,0.068143078,0.026436383,
-0.0019833355,-0.035688556,-0.011963133,-0.026125889,0.018729521,0.026103568,-0.038641316,-0.048557237,-0.017038509,-0.019650238,0.045968989,0.0084092917,0.0058611095,-0.031225628,
-0.016600082,0.0092779228,0.075977783,-0.022173479,0.031979078,-0.021994027,0.0062823764,0.0024567976,-0.0031191414,0.0023135241,-0.0026882186,0.037819794,-0.040870708,0.051827432,
0.035212264,-0.060050011,0.011844815,-0.097037488,-0.063770204,0.012796478,-0.0053493365,0.036193781,0.011261266,0.018388584,0.028788973,0.025665294,0.033511159,-0.040568263,
0.0068566514,0.039862572,0.0045019014,-0.043611965,0.026418817,0.047430675,0.042490313,-0.018551202,0.0061885261,-0.01699052,0.023576216,0.0068858651,0.02169309,-0.013911083,
-0.073974242,0.035047744,0.0067734375,0.073971768,-0.00010586615,0.057441342,-0.022492908,-0.031055338,0.013153884,0.036664692,-0.0084237509,-0.032822674,0.059424635,0.04112669,
0.0188278,0.019754576,-0.047167925,0.020268233,0.010203829,-0.03564798,0.031616759,0.013378364,-0.006542691,-0.0072577852,-0.011176493,0.0017610523,0.0021394807,-0.034224892,
-0.10687364,0.024947114,-0.053791252,0.039563791,0.026385183,-0.04857832,-0.038912974,-0.11579625,0.00057870107,-0.060879404,-0.0079176261,-0.043680836,0.099589052,-0.02242815,
-0.021202067,-0.049429329,0.075847979,-0.064516473,-0.048198884,0.044282919,-0.0081282525,-0.030164273,0.027496432,0.0023893498,0.005834285,-0.039848337,-0.012594913,0.11090824,
-0.11147349,0.01234612,-0.1032429,-0.07050013,0.060119967,0.038167611,-0.073238712,-0.043691404,0.003199477,0.011070888,0.030434623,-0.028212975,0.17816608,0.055234508,
-0.037529811,0.056372178,0.027155908,-0.015288109,-0.02093591,0.013569525,-0.0020961035,-0.044824205,0.0067944817,-0.0018342172,-0.031280413,0.010005809,-0.027968748,0.019705015,
0.029295055,0.010084784,0.0076923054,-0.07113991,0.039817361,0.0062496638,0.02860898,-0.044955305,-0.0052446669,-0.016528608,-0.0062877854,-0.015419838,-0.013251424,-0.0034042906,
0.024436621,0.010971997,0.023206584,0.07149092,0.013553562,-0.0079368818,-0.029649524,0.025823963,0.0084247367,-0.0097953127,-0.027110682,0.017723959,0.033201866,0.0087447368,
-0.00024580906,-0.0021384669,-0.0053397743,-0.00196168,-0.0045362906,-7.4077452e-05,-0.00064044646,0.0020439232,-4.0547637e-05,0.0038652963,-0.0035417202,-0.0064909704,-0.0057902479,0.00013439446,
-0.0028851526,-0.0047205485,-0.011375283,0.0092676,-0.0037949427,-0.0021130116,0.0011153358,0.0042295096,4.8829142e-05,0.0030455003,0.0024373454,-0.0091695203,0.0035237913,-0.0015578375,
0.0027323393,0.0004429056,-9.9956431e-05,0.0030465247,-0.0040795284,0.002466254,0.00043083063,0.0037009292,-0.0007717159,0.0017535761,-0.00080846024,-0.0013613219,0.00187353,0.0012138353,
0.0036696017,-0.00078648805,-0.0030449929,0.00014284546,-0.0025774026,-0.00085501392,-0.0001118579,0.0038884321,-0.001220797,0.0043362132,-0.00078030192,-0.0027977852,-0.0012512271,3.1775411e-05,
-0.00086427735,9.2942331e-05,0.00038440553,0.0012057807,0.0006513233,-0.00054758175,0.0003730988,-0.0015416864,0.00098391938,-0.0036080871,-2.1813577e-05,0.0021237123,0.0026841808,-0.0020197787,
0.0073609058,-0.0032473067,-0.0033823028,0.0053905258,-0.0011335164,-0.0018138636,-0.0014668585,0.0017683688,-0.0011546792,-0.0010161135,0.0054498567,0.0025375801,0.0031774799,-0.0010432141,
-0.0084762731,0.0062943086,0.0063143428,0.0010939709,0.0048485499,0.0018918378,-0.00055811014,0.000880716,0.0023276763,-0.00066888136,-0.00019567707,0.00076445702,0.0018362278,0.0041746871,
-0.00012205518,0.0028965081,0.0032992029,0.0025806275,0.0013883295,0.00031750655,-0.0013684024,-0.0012901764,0.00045151962,-0.00047368624,-0.00079228866,0.0019784484,-0.0020275323,0.0021821714,
0.0023008949,-0.0013715674,0.0002743279,-0.005059479,-0.00073126146,0.0013221007,0.00015829541,0.0026795357,0.0010792231,-0.0011395937,3.0743221e-05,0.0013928723,-0.00032445315,0.0018583437,
-0.0017047466,-6.4698783e-05,-0.00041981633,-0.00042185706,-0.0010296915,0.0038411215,-0.00039742005,0.003250895,0.00018725796,0.00062393305,-0.0026832762,-0.005274663,-8.0660902e-05,0.0014271642,
0.00032562062,0.0017012445,-0.0084166917,0.0036858549,-0.00053793853,-0.00019599034,-0.00072099661,0.0045677143,-0.0012217474,-0.0049253645,-0.0014970312,-0.0022439375,0.012972764,-6.9827938e-05,
0.0025974826,0.0027138674,-0.00053758526,0.00082551731,-0.0016515879,0.00016292761,0.0012610274,0.00032348673,0.00027802991,0.00049310776,-0.0015277104,0.00076247163,2.4844819e-05,-0.0017316475,
0.0012330798,-0.00064339506,-0.0013892996,-0.0010655544,0.0011691929,0.00021819004,0.00073975077,0.0011949585,-0.0010180423,-0.00054743047,0.0010296302,-0.0020328755,-0.0016548266,-0.0011282688,
-0.0010800935,0.00061288323,0.0019704337,-0.00032526773,-0.0017815717,0.0018611262,0.0011266303,0.00012352232,0.0011392132,0.0010409226,0.00068121935,0.0021932814,-0.00085103097,0.0014526868,
-0.094752821,-0.0041597862,0.02761878,-0.0011596934,-0.056309849,0.0062599095,0.0066401116,-0.027096501,-0.011077088,-0.025454662,0.0038502328,0.020780256,0.035541277,-0.0058702203,
-0.036748657,0.0047450601,-0.056541851,0.013290578,0.037825068,-0.047495413,-0.0041831281,-0.0076109015,-0.02039446,0.0045813909,-0.0029131853,-0.11646583,-0.070248683,0.057947148,
0.0181365,-0.0081237411,0.01265259,-0.028518298,0.029194338,0.0015296371,-0.01629553,-0.0070880381,0.013110045,-0.034943065,0.0037173921,0.032741803,0.0043760808,0.003232367,
0.017417271,0.032812747,0.013769629,-0.050576567,0.039146269,0.0062730265,0.0025730401,-0.00094987768,-0.0013479216,-0.026237422,0.010643999,-0.0016739217,0.00061035759,0.0052815275,
-0.00063922568,0.035507235,0.0085257584,-0.034429897,-0.040482946,0.0046247492,0.011243277,0.0046561922,0.0036921276,-0.0098490321,0.0020260236,0.011524841,-0.020156228,0.014493653,
-0.019166009,-0.043751924,0.042532042,0.02277891,-0.05539054,0.042709312,-0.016635374,-0.012140186,0.00031810097,0.033166126,0.0094842533,0.03068651,0.023756694,0.004678768,
-0.016938059,0.065841871,0.016893521,0.074741576,0.077393052,0.028055682,-0.025431571,-0.0062481611,-0.0071850752,-0.0016688695,-0.048756742,0.02313794,0.038026452,-0.00030133393,
-0.020065447,0.012086804,0.024569945,-0.023996599,-0.0079177936,0.022185678,-0.002333438,-0.020098601,-0.0043408145,-0.0034680727,-0.0019577782,0.023409846,-0.048194445,-0.009444309,
-0.089568182,0.015841581,0.10655257,-0.054061917,0.08300553,0.0025417458,0.015005158,-0.10665064,-0.023248925,-0.035419252,0.02040506,0.021459757,-0.11448654,0.083131049,
0.0040430825,-0.0020709253,-0.02377081,-0.072890869,0.013466844,-0.0065722903,-0.0063284197,-0.034409319,-0.0028276382,-0.073146144,-0.023642316,0.059697431,-0.054720221,-0.049851361,
0.015499232,0.014275137,-0.1204462,-0.06461492,0.085491744,0.048990865,-0.01521646,-0.037331547,0.0058617849,-0.042434523,-0.013492744,-0.024945289,0.019735974,-0.001258667,
-0.05588665,0.02982651,0.085719586,0.035056312,0.027394742,-0.0022018342,-0.00033454256,-0.042745813,0.018524878,-0.031596244,0.014577215,0.072708361,-0.0017864563,0.0030110654,
-0.01162886,0.0063574974,0.024166606,-0.014668317,-0.011281903,-0.0074426474,0.0067128395,-0.0038116404,0.0056907861,0.023514073,0.0054712915,0.036679881,-0.020410947,0.029440379,
-0.039685026,0.0048217402,-0.007434732,0.022072331,-0.012291422,-0.0017839772,-0.004962731,-0.0065730419,0.0077293635,-0.028512516,0.015615471,-0.0010994524,-0.0072359179,-0.02113423,
-0.029238845,-0.01961253,0.038979833,0.11647374,-0.016684548,-0.0058347731,-0.030550684,0.081614551,0.037659852,-0.024655577,0.0093700524,0.046568397,0.17598074,0.023908649,
0.27786513,0.11598036,-0.063862585,-0.098255275,0.49805243,0.017790046,0.14461709,-0.10902413,0.12867868,-0.037096109,-0.33441443,0.30384354,-0.24339308,0.33764964,
0.0075169178,-3.2427279e-05,-0.0098907152,-0.0098224229,-0.002236067,-0.00066099869,-0.0036492774,0.0052916182,0.0011680296,0.0030552908,-0.0025915768,-0.001535668,-0.00073622698,0.0069092564,
0.10883578,0.10823887,0.41912877,-0.28558888,-0.013562653,0.086287316,0.26416759,0.15881214,0.027775452,0.26471728,-0.19995458,0.24705726,-0.28205812,-0.53871902,
0.001423167,0.0037521534,0.0027611633,-0.01032849,-0.0085690677,-0.0040431531,0.0062407476,0.0067478171,0.0012647795,0.0020829173,-0.0052008038,0.010386608,-0.015897908,-0.015333242,
-0.0092127005,0.0063098163,0.0098373314,0.0069025625,-0.012213863,0.01656741,-0.011148789,0.0077915793,0.0037535184,0.011252499,0.0050281309,0.00077550291,-0.0070270329,0.010162089,
-0.001043322,-0.002667514,0.0011138936,0.00083433543,0.0030701814,0.0020572479,-0.0024855246,0.004341717,0.0056185671,-0.0014468348,-0.0074736953,-0.00098344544,0.0031706012,0.0048695292,
-0.026326113,0.034784728,-0.038453279,-0.18188299,0.12132035,0.077407591,-0.052170371,-0.016360455,-0.027057969,0.091237834,-0.011903921,-0.17737917,-0.081509272,0.045933713,
-0.0090940275,-0.065221821,-0.011700939,0.21660403,0.1211672,0.054679865,-0.022764467,-0.17386032,-0.046757888,0.07222012,0.053843219,-0.16317484,0.33429177,0.0029019939,
-0.11234412,0.21244828,0.23519869,-0.39600781,0.159973,0.06301736,-0.092132672,-0.26189169,-0.2277474,0.1657969,-0.15563981,0.32542009,-0.52720569,-0.64837758,
-0.041115916,-0.030509407,0.059665378,0.019692133,0.059478867,0.019675625,0.025077861,-0.064676516,-0.0085401308,0.0067308809,0.025497495,-0.0053044943,-0.065648465,0.0060452814,
0.054390566,-0.015079878,-0.086611216,0.043150121,0.013922118,-0.037379296,0.094377159,0.17344742,-0.032315471,0.016129037,-0.061305882,0.0092439974,0.044500204,-0.10533327,
-0.023304338,0.018180777,0.040497877,0.022269204,0.021068547,-0.012787376,-0.027880105,-0.018454009,-0.00084919097,-0.01675439,-0.021873996,0.060579433,-0.015675911,0.04240238,
0.02241107,-0.013767618,-0.050733697,0.041452278,0.0078260359,-0.038239403,0.016090308,0.05250331,-0.017292946,0.026723684,0.050703003,-0.032243715,0.0161389,-0.015092953,
-0.066011106,0.042892671,0.065490889,0.0082993634,-0.05465255,0.010578787,-0.00086969676,-0.016171569,-0.011605757,-0.025765887,-0.039163929,0.073019541,-0.07993985,0.090809987,
0.0037147202,0.041413193,-0.013317632,-0.066579146,0.026319676,0.075771386,0.018555006,-0.018110292,-0.011483675,-0.003593715,0.006276544,0.020631713,0.014669375,0.040486847,
-0.064132943,0.020009691,0.036173431,-0.03183413,-0.035568257,0.012285335,-0.023114007,-0.046583687,-0.014222224,0.039750106,0.010121295,0.03317041,-0.08866449,0.077842306,
0.016381144,0.0040117718,-0.016233956,0.018944222,-0.0072784271,-0.0088788489,0.027258285,0.03642576,0.013440839,0.012072653,0.0072408145,-0.0069435954,0.031260047,-0.034137701,
-0.025466892,0.042454307,0.0091193766,-0.093408325,0.14961582,-0.018945561,-0.024151086,-0.19987971,-0.0098890224,-0.1020348,0.067326042,0.081674584,-0.020436193,0.056192973,
-0.010803844,-0.0066890651,0.057636625,-0.0065334239,-0.098993671,0.04742142,-0.011550478,-0.035346927,0.035839761,-0.0033613061,-0.015490355,0.025129364,0.067866598,0.090566775,
0.033756715,-0.058155708,-0.1346994,0.0040399304,-0.003152676,0.0012314456,-0.051883363,0.075105681,-0.061686372,0.014675033,0.002185878,-0.026006912,0.062289759,-0.090375338,
0.036643308,-0.006957211,0.060804961,-0.080805621,0.076536134,0.030832579,-0.0082424089,-0.030688326,0.022210776,-0.040919382,-0.018291004,0.099947535,0.018529698,-0.032503447,
0.0045458653,0.066072903,-0.011263894,0.0042132748,-0.04118967,0.034467573,-0.010209037,0.0235948,0.025494628,0.0057498544,-0.010546772,-0.016485983,0.03829738,0.048164829,
0.020129594,-0.052402586,0.031102033,-0.055772402,0.080216423,-0.012713758,-0.00062456595,-0.010811344,-0.0088927782,-0.016438778,0.0025025585,0.046145118,0.016093376,-0.071562917,
0.00098325905,-0.0033948097,-0.00020394805,0.00037209688,-0.00013763304,0.0001562429,0.00094980388,0.0018027394,-0.0004163112,0.0029591436,-0.0028527311,-0.00083509456,-0.0045506691,4.2919549e-05,
0.0028095599,0.0016531822,-0.0067856937,-0.00098194837,-0.0016130586,0.0020984423,0.00032485278,0.0036069133,0.00080740268,0.0015988042,-0.0013692525,-0.0020225935,-0.00063964998,0.005050913,
-0.00084638922,0.001135118,0.0045999297,-0.00061204344,0.00074975525,0.00079373589,-2.8742399e-05,-0.0026075074,0.0010024269,-0.0022550822,0.0019693664,0.00063191378,-0.0008255352,0.0017528739,
-0.0010905565,0.0013250716,0.00544735,-0.0012638677,0.0019680258,0.00060842679,-0.00076131545,-0.0027310263,-0.00074890453,-0.0035217237,0.0027928054,0.0021103349,-0.0015861551,0.0031365957,
0.00013865781,0.0013955898,0.0023484861,0.00041929927,0.0026951063,-0.00025925578,0.00030042546,-0.0015120707,0.0020814971,-0.0035006074,-0.0007642286,0.0023739055,0.0035718679,-0.001733155,
0.00036449541,0.00036558991,-0.0042599373,0.0057356057,0.0035745457,-0.00069908114,0.0014155209,-0.00056820996,-0.0026211579,0.00030052118,0.00011154051,-0.0033600745,0.00096918827,-0.0053717477,
-0.0022700218,-0.0017882149,0.0032961176,-0.0018642633,0.0043959309,0.001285991,0.00060997285,-0.0010819103,0.00056643747,-0.0015890883,0.0015082335,0.002977044,0.0030434071,0.00019615342,
-0.0025608806,-0.00013741348,-0.0016928112,-0.0046126191,0.0031048409,-0.00098844488,-0.001100318,0.00036451243,1.7605107e-05,-0.0036935457,0.0014005795,0.0011215069,-0.0040461462,0.0020210175,
0.00036665147,-0.00070664149,0.0034751451,0.0057379196,0.00040483151,0.0019919901,0.00076789766,0.0050176121,0.00062935307,0.0008713597,-0.00085901321,-0.0011469792,0.0062716261,0.0031147179,
-0.0025205878,0.00012346697,0.0010170222,0.00046385677,0.0014529375,0.0012261197,0.00032930365,-0.0020880683,-0.00048312087,0.00065305923,-0.0024131258,0.0012187268,-0.003276537,-0.00024147063,
-0.00041918462,-0.00010401099,-0.0039078235,-0.008926707,0.0048263585,0.0010232636,0.00048109735,0.0053717856,-0.0015665852,-0.0031840233,-0.00064550054,-0.0035484373,-0.0033820216,0.0023114921,
-0.001337515,0.0025099397,-0.00053860966,-0.0022967499,0.0037569446,-0.00097307621,-0.0010648377,-0.0040493929,-0.00019122738,-0.0049231149,0.00076013376,0.0010567308,0.0014398787,-0.0011173719,
-0.0026478953,0.002622783,0.0016315819,-0.0048607492,0.0014077977,0.0017721665,0.00036015049,-0.0031859955,0.00038073411,-0.0025880234,0.0024419975,0.0031911104,-0.0027807441,0.0040756465,
0.0010548674,0.00057262914,0.0038559338,0.00045001246,-0.00021925146,-0.00056721238,0.0011574563,-0.0027170522,0.0007150134,8.3248949e-05,0.0001601783,0.0015167836,0.00093684928,-0.0011487339,
-0.052563942,0.023684146,-0.02499945,0.016343211,-0.032565414,-0.0091848385,0.0015982367,-0.0085464567,0.00018515407,-0.0045778872,-0.033432697,-0.027548815,0.0044172164,0.035825315,
0.008512293,-0.04455353,-0.035033488,0.010416828,0.050855347,-0.039572266,0.010299622,-0.012201907,-0.044468095,0.015756563,-0.0026925424,-0.099338121,-0.080250217,0.078008641,
-0.02132985,-0.018806746,-0.02349495,0.0036366633,0.023085886,0.015698823,-0.022352832,0.003044447,0.0052209777,-0.02287443,-0.0043003976,-0.023172751,0.035477868,-0.03717249,
0.002691042,-0.0050665734,-0.045053784,0.010966698,0.013860804,-0.0060282784,0.0010928561,0.023233323,-0.0065837392,0.019170233,-0.00086373296,-0.051730562,0.04099614,-0.03281662,
-0.032389168,0.027547209,0.0063031075,0.01152715,0.0068973,-0.022056974,0.016483118,-0.033894115,-0.0064770301,-0.026764602,-0.015804332,0.033831948,-0.021188511,0.060241803,
-0.065532129,0.039208538,0.033529514,0.079263079,-0.030383698,-0.0052649278,-0.004981244,-0.050009465,-0.00037318064,0.049889806,-0.027767815,0.056037851,-0.00046077894,0.046886672,
0.0012420342,0.06354715,-0.041399238,0.059308065,-0.069498255,0.02639488,-0.052386044,0.012331042,0.0077223995,0.040534381,-0.05792225,0.010658604,0.092993579,0.0045373482,
-0.033808635,0.0032197592,0.02121398,-0.066446811,-0.014201848,0.010176287,0.0025270957,-0.049701364,0.0090917473,-0.020082892,0.024891604,-0.0045320814,-0.10149621,0.017014307,
-0.023460507,0.039393639,0.010707381,-0.0081088619,0.12679716,-0.03766646,0.0062463621,-0.059871835,-0.022379731,-0.050730998,-0.00030285233,-0.024056937,0.032541873,0.088336734,
-0.014741542,-0.00845042,-0.042768462,-0.068663869,-0.003659533,0.022251271,-0.018310438,-0.053078816,0.027034508,-0.073054843,-0.00262899,0.063644722,0.014597217,-0.010919283,
-0.012480068,0.028833948,-0.058452652,-0.035556023,0.075843709,0.043156284,-0.0026595742,-0.091571515,-0.0083623992,0.023128842,-0.053257262,0.020904778,0.0081061351,0.078782486,
-0.029707383,-0.020563458,0.032346444,-0.00033143621,0.0032428302,0.007439991,0.0022709419,-0.034355534,0.0073273544,-0.045652821,0.020210763,0.0019787588,0.046134534,0.0074227145,
-0.0021495561,0.01460392,-0.017477715,0.022327401,-0.016294575,0.002433402,-0.0052734764,0.021162698,0.017662033,0.022050779,-0.0040273187,-0.040192829,0.04132453,0.02308065,
-0.0015674153,-0.018323366,-0.015255191,0.00533574,0.060871039,-0.00029478514,-0.013929222,0.028106967,-0.027562999,-0.0345608,0.0021535658,-0.010916017,0.0099903097,0.00065958367,
-0.053204159,-0.031673372,0.10259691,0.047140875,-0.1041421,-0.0031504681,0.0013343458,0.034564457,0.011734747,0.090423194,0.037225261,-0.016606505,0.044543038,0.12507838,
0.20694727,0.10636527,-0.028756558,-0.27404298,0.33875905,0.039692292,0.030429498,0.058943714,0.074138283,-0.18875256,-0.047175468,0.15104786,-0.11877962,-0.16249624,
0.0046773895,0.004103504,0.0017255539,-0.014519876,-0.013837962,0.0028055026,-0.00016365623,-0.0029817582,-6.1756745e-05,0.0019801435,-0.00067394274,0.0053939485,-0.0031388839,-0.0065770536,
-0.11872091,0.22924247,0.26061799,-0.37880413,0.1549582,0.070448821,-0.067388227,-0.26290742,-0.21636194,0.16587856,-0.17595101,0.32837412,-0.53322038,-0.62632194,
-0.0090228683,0.004929856,-0.0097576026,0.0021524392,-0.0001256924,-0.00033694117,-0.0050370548,-0.0081717978,-0.0020744398,0.00099006387,0.0006969575,-0.0038780842,0.0086870611,-0.004395996,
-0.0086598299,-0.00564388,0.0088904149,-0.010273397,0.0060568028,0.003152242,0.0017402467,-0.0066197625,0.0002792648,-0.0067242232,-0.0012666944,0.016923469,0.0021562444,-0.0063026211,
-0.00032835629,0.00070524953,0.0078141039,0.00075051637,-0.004436266,0.0040950864,-0.00014830962,-0.001872405,0.0014331471,-0.0015952118,-0.0017681459,0.0017855721,-0.0019103646,-0.00057661333,
0.03047412,-0.05539776,-0.1975083,0.12710652,-0.0061726344,-0.0071380707,-0.049004821,0.060580528,0.00066100448,0.021058986,0.01814692,-0.3454119,0.30096481,-0.086851721,
0.040475251,-0.058079872,0.10213281,0.059853676,-0.079181353,0.12811717,-0.051784627,0.18896984,-0.042077297,0.07461724,0.062784669,-0.086768844,-0.058471264,0.16362855,
0.54594309,0.31652665,0.70724466,-0.21604017,0.54332696,0.10955834,0.049679745,0.37167824,0.12704597,-0.058136159,0.077110948,0.45692364,0.063768453,0.41292996,
0.013006823,0.038378928,0.027723258,-0.01755193,-0.011480745,0.006147123,0.0062391636,-0.019886026,-0.018208855,0.037619241,0.011247238,0.031872621,-0.06463783,0.065158137,
-0.027072708,0.0075216987,-0.069585525,0.18068072,0.065593331,-0.0044651904,-0.013121638,0.031613739,0.039824418,-0.0076320304,0.065386728,-0.027581027,0.1989366,0.010801823,
0.049544985,-0.030491189,-0.022509092,0.070044949,-0.014303439,0.018451551,-0.025829159,0.060960284,-0.00013314008,0.029210197,-0.0030279871,-0.0062950911,0.085559476,0.010158131,
0.018234107,0.01311989,0.010240816,-0.055394837,0.026383385,-0.0066883606,0.024797066,-0.039080705,0.014695501,-0.010733126,-0.016379427,0.034338319,-0.056007886,-0.063942999,
-0.013175047,0.0014287066,0.0016449001,0.0085807201,-0.027934672,-0.011172237,-0.00077276343,0.0066511144,0.017171849,0.014386708,0.0029753336,0.027036081,0.023709834,-0.0054932917,
-0.0032861257,0.0036082214,-0.016724399,-0.022900906,-0.0092829119,-0.024960225,-0.017419101,-0.0043468361,0.0017352453,-0.021938724,-0.0042816029,0.035741909,-0.034176278,-0.00046242352,
-0.037173931,-0.013785623,-0.030215377,0.076121634,0.018382675,-0.0051306771,-0.024491958,0.05460891,-0.0051617847,0.035176301,-0.021843335,0.022943531,0.11260981,0.0058655587,
-0.0059052868,0.0078362569,-0.004639219,-0.026246022,0.0075858995,-0.0021286195,0.011444913,0.0009130921,-0.019882216,-0.014992901,0.0042496724,-0.02432052,-0.075081523,0.0036101768,
-0.011914793,0.045652816,-0.027673672,0.045527394,0.027169352,-0.043020506,0.032363435,0.059941048,-0.023173232,-0.0060076467,-0.0085213866,0.0059831016,-0.04273052,0.027587492,
0.024045939,0.014704041,0.095370374,0.061581806,-0.04357381,0.001565454,-0.014489416,0.0123813,0.015975016,-0.015226371,0.03203227,0.086133343,0.10874909,-0.029483438,
-0.030380328,-0.039673338,0.17011633,-0.097957808,0.20324659,-0.025150346,-0.018415468,-0.10805446,-0.033844257,-0.10772057,0.099705536,0.12656553,-0.062947423,0.11872455,
-0.0082436755,0.019205279,0.019909737,-0.054294541,0.014303509,-0.022870568,0.0024164212,-0.015216211,-0.011481649,-0.04241952,0.030803062,0.032948622,-0.076916646,-0.030918989,
0.018634706,-0.0077703726,-0.042457804,0.053892244,-0.053859976,-0.0032479582,0.016308388,0.03404595,-0.0017929237,0.026457363,-0.001134153,-0.0028698765,0.0059066699,-0.043618488,
0.00045413707,-0.024227608,0.04448442,-0.043800018,0.082314805,-0.037136784,-0.024825243,-0.053161169,0.0096980891,-0.03387098,0.029171122,0.046647727,-0.05180069,0.011325616,
0.0037345749,0.0025746601,-0.0033245205,-0.0045151433,0.0017277066,-0.0018307753,0.0025428315,0.0038685792,0.0018223614,-0.002772234,-0.001816629,0.0013886588,-0.0078282756,-0.0017795219,
-0.0095968108,0.0033689895,0.001960697,0.0038622639,-0.00459888,8.7753679e-05,-0.00067515466,-0.0013709417,0.0017816637,0.0043306971,0.001490735,0.00084631783,0.0013688816,0.0035335994,
-0.0011759168,0.001427573,0.0018128361,0.003933022,-0.0031471104,0.00095860806,0.00066879735,-0.0028522168,-0.0016885264,0.002105261,0.0004058076,-0.0028925731,0.001407182,0.00032365006,
0.0015408867,-4.7425009e-05,-0.0031243632,0.00021202198,0.0042421311,-0.0019175952,0.0012999495,-0.0033580129,1.578102e-05,-0.0021654552,-0.0013890294,0.0011538875,-0.0032101407,-0.0010565066,
0.00010977352,0.0021341665,0.0031415527,-0.0016576247,0.0014878541,0.0010835615,0.00042839887,-0.0016771813,0.0002782793,0.0019895241,-0.00069917646,0.0011440903,0.0008738111,-0.0014050671,
0.00046665341,-0.0016027873,-0.0047054493,0.002065734,-0.0010540131,0.0041214628,0.00041698448,0.0017130254,0.00090531576,0.0019775861,-0.00063346763,-0.0039338787,0.0062071108,9.9738444e-05,
-0.0014808647,-0.0011486738,0.0029426429,-0.0030839663,-0.0025683352,-0.0013576199,-0.00080155289,0.002281056,0.00067870655,0.003015031,0.00133543,0.00046421825,0.00074321851,0.0014508962,
0.0012334194,-0.00021902155,0.000538482,-0.00035364895,-0.0038127929,0.00096068491,0.0012762987,-0.00082261845,0.00016301109,0.0031705892,-0.0010106273,-0.0022701009,-0.0014981225,0.00031329288,
-0.0030237664,-0.00077706725,6.3636144e-05,-0.0044825132,0.0018036487,0.0010446784,-0.0029261851,0.002648526,-0.00080545296,0.00038450654,-0.0019706948,0.00084132968,-0.002938924,0.00083517388,
-0.0034548052,0.0023130835,0.00045677753,0.0028776892,-0.0011520578,0.00027690715,-0.0029294328,-0.0047927132,-0.0014309916,-0.00052223018,0.00067848942,0.0016732349,0.0041474516,-0.0042382751,
-0.0018254561,-0.0012910373,-0.00027038692,0.0016297885,-0.0020202141,0.00043242404,-0.0016982185,-0.0008214637,-0.00012063808,0.0056874142,-0.00039464822,-0.0038915626,0.0017049741,-0.00046653522,
0.00036525302,0.00098266618,-0.001284307,0.0011333295,-3.3436559e-05,-0.0010091084,-0.00021568173,0.00042084135,-0.00135791,0.00097194836,7.9059832e-05,-0.0012686173,-0.0046663164,0.00027834156,
-0.0019166434,0.00078204878,0.00042080487,-0.0019180973,0.0030502105,-0.00030613226,0.00043661826,-0.00084499797,-0.00054898694,-0.0025690218,-6.9140248e-05,0.0027154248,-0.0029771388,-0.0028833204,
0.00092741476,0.00074873343,-0.0053829736,0.0026616454,-0.0015127489,0.00030850214,-0.00097350133,0.0027717055,-0.00071089939,0.00082293691,-0.0018571696,-0.0058597308,0.0037764684,-0.0015706468,
0.034137156,0.010708741,0.061049671,-0.017297007,0.00085748026,-0.0067153214,0.0016635218,-0.0030150017,0.013366457,-0.02324533,-0.050401669,-0.01951452,-0.0051994847,-0.057426708,
-0.057105739,0.024886136,-1.1103538e-05,-0.070374596,-0.020288384,0.024681742,-0.0085322637,-0.047463626,0.016291682,0.04276282,-0.034521744,0.056170343,-0.0051211879,-0.011878086,
0.039494224,0.0082508165,0.010730068,0.028793526,-0.010168674,0.0064557023,-0.0083027924,0.029302579,0.00059765293,0.013948563,-0.024936633,0.013482652,0.029292968,0.010442095,
-0.038477262,-0.022909738,0.012582015,0.0089295291,-0.017780073,-0.00045358275,-0.011700851,-0.028125345,0.0045388237,-0.01883356,0.04127476,-0.024859883,-0.0023335209,0.034826965,
0.0024436963,-0.028511176,-0.0099368925,0.036397263,-0.026153671,-0.0039798668,-0.013193633,0.0077697625,-0.00019685869,0.017609328,0.010381323,-0.0059218884,0.03341873,0.017255285,
0.0086503715,0.03041956,0.053273527,0.032934049,-0.051801838,0.013255723,-0.0044349848,-0.0062711921,0.0087965183,0.0025854712,-0.0044278298,-0.02273162,0.08459325,-0.048785126,
0.0021121886,-0.048115799,-0.022866583,-0.0049570569,-0.047259808,0.0017398883,-0.00059669154,0.01388366,-0.04029134,0.0084832966,0.025916259,-0.010169273,-0.029239437,-0.043497246,
0.031471726,0.052333887,-0.022034827,0.0090642504,-0.0035023226,0.015098667,0.008443159,0.018447955,0.0089839953,0.040550719,-0.069555736,0.045488302,-0.017467463,0.013526027,
-0.038698286,0.0044949473,0.042118118,0.02540403,0.029731685,0.0088286988,0.0063690079,0.056330613,0.011644621,-0.024073249,0.0068980863,-0.01266592,0.016840657,0.073139557,
-0.034285008,-0.034646366,-0.012353324,0.043187679,0.035069882,0.0038061676,-0.0010090107,0.004916706,-0.027846755,-0.0029901464,0.01441918,-0.044759085,-0.011066591,-0.04393473,
-0.0066915009,-0.010529653,-0.024249612,0.083527792,0.045166952,0.0054644799,-0.010682729,0.0279224,-0.046282941,0.023217916,-0.0017987535,-0.043527411,0.024941779,0.016603072,
-0.015556732,0.0075175971,-0.027558203,0.0072475212,0.0051112815,0.013325031,-0.0035437837,0.0035063918,0.0036544764,0.0011398222,-0.040007947,0.0036533404,-0.015168106,0.013209191,
0.0099539328,-0.0092515242,-0.02352599,-0.0024962688,0.0085229476,-0.0097397331,0.0057944595,0.013126867,-0.0032676778,-0.014132641,0.010427983,-0.014783351,0.0031130781,-0.017875189,
-0.0059813469,0.003466654,-0.029896313,-0.0025490034,0.04547434,-0.0071083158,-0.0025034082,-0.024567815,-0.0040409781,0.029288266,0.01274801,-0.036626278,-0.013272096,0.037014314,
0.058681575,-0.033039678,0.017469067,-0.063542119,0.049255955,-0.040372063,-0.014427515,0.040803849,0.021895807,-0.053673745,0.022960818,-0.027837827,-0.01258992,0.0063669959,
0.0090830804,-0.18717501,-0.043955023,0.22128067,0.31218689,-0.13766509,0.13390061,0.059177054,-0.11645829,-0.22231905,0.19185017,0.043147091,-0.18586846,-0.33859026,
0.00091623415,-0.00089780554,-0.0073418162,0.0035959029,0.00092737384,-0.00054945308,-0.0018173342,0.010995596,-0.0027365437,-0.0044868143,-0.00016057065,0.0014954512,0.0068427206,-0.014946859,
0.53116334,0.32107004,0.71952906,-0.21267745,0.50573299,0.11294605,0.059283369,0.36636714,0.12040555,-0.056943092,0.081825366,0.47556274,0.061251483,0.40295427,
0.0099476113,-0.006087269,0.01544048,0.012781738,-0.0075313664,0.0033660576,-0.00097635504,0.0094040076,-0.0021339834,0.0016416979,-0.00063039684,-0.0064730068,0.0025585676,-0.0033749509,
0.0093266271,-0.0052557675,-0.048144356,0.0081385276,0.012498191,0.00061911162,-1.8995527e-05,0.027669677,-0.0072542587,0.0069797153,-0.003688837,-0.037958185,0.020293206,-0.0017980638,
-0.0018705074,0.0060730007,0.0053742188,0.0015340075,-0.0061876231,-0.0030348296,-0.00023533515,0.0049177786,0.0029501495,0.0074272066,-0.0030961265,0.0058385805,-0.012296473,0.0083878472,
-0.074631497,-0.16474457,-0.071923265,0.16621354,0.091027503,-0.019862769,-0.011100139,-0.11066951,-0.077979965,0.0067464646,-0.014748896,-0.0040666652,0.070880533,-0.031016675,
-0.14979109,0.066196063,-0.12951516,0.17726628,0.093171047,-0.15194017,-0.030502674,0.082461833,0.0096977197,0.084558963,-0.12097085,0.052171006,-0.29375891,0.11636837,
-0.2806305,-0.21432873,-0.46345496,0.61322331,0.46175142,-0.031620278,-0.20726982,-0.040655685,-0.14050758,0.1411919,-0.0082008719,-0.47568182,0.25198542,0.5172424,
-0.080834433,0.018887651,0.041191321,-0.0017181242,0.040581451,-0.0024604204,-0.013308315,-0.12021553,-0.014264731,-0.049121105,0.0043445459,-0.064511156,-0.013792187,0.051643643,
0.026872764,-0.28147572,-0.049575865,-0.039859343,-0.079127094,0.015266591,0.007182182,0.093645839,0.025004993,0.03393208,0.16694398,-0.18758819,0.18905837,-0.053163303,
-0.0051094057,-0.055847984,-0.039527596,-0.011814413,0.0022845692,0.0063741189,0.0071677881,0.039655549,-0.022241774,0.0084918218,-0.0081152243,0.019776202,-0.052273707,0.025063164,
-0.010421977,-0.044760655,0.0004150906,0.073157569,-0.0023127765,0.0034778603,0.012663183,-0.032623714,-0.004654243,-0.032173704,0.049737238,-0.031512189,0.042288722,-0.01095718,
-0.012810852,-0.024952231,-0.043018855,0.099693161,-0.071376539,-0.018350105,-0.0059013508,0.041216339,0.012781851,0.079491052,-0.031962736,-0.031892286,0.089598561,-0.016321753,
-0.016664477,-0.0051721851,0.032496848,0.027342072,0.010810288,-0.0022304074,-0.015321977,0.013639954,0.011669783,-0.037990581,0.003431018,-0.0063889316,0.033447644,0.034275296,
0.048633863,-0.065550013,-0.040908324,-0.029028043,0.023500609,0.020283626,-0.0039764445,0.063888514,-0.02188251,-0.0038352292,0.038103999,-0.0037058224,0.068885985,-0.0096921833,
-0.021916742,0.020621667,0.019799236,0.032542253,0.0056744538,-0.031755284,-0.0093944692,0.011374893,-0.015382682,-0.026307006,-0.021298895,-0.024080958,-0.06649533,-0.021422592,
0.040256962,0.014836385,0.07600078,-0.20596839,0.032366131,-0.013644548,0.042473288,-0.050457127,0.026001146,0.05053291,0.0021981194,-0.015925916,-0.22527644,-0.017096119,
-0.0069953521,0.095767659,-0.018984572,-0.06091609,0.073075513,0.029914463,0.0089578675,-0.13618218,-0.012136942,0.017204319,-0.023120718,0.0050707003,-0.020697483,0.027919999,
-0.026895494,-0.09868522,0.069151077,-0.049776507,-0.0060634291,-0.0015135331,0.034283308,-0.01055171,0.0055090098,-0.12844134,0.28093297,-0.0062443963,0.040074294,0.061159633,
-0.059909966,-0.012567774,0.026245056,0.037143115,-0.03052797,0.0095788899,-0.014244599,-0.074944956,-0.0045441461,0.02543782,0.042539145,0.038308815,0.027482334,0.01621558,
0.019543068,-0.039765849,-0.012729465,-0.018912435,-0.024879388,0.010639767,0.0083551056,0.033220806,-0.028562872,0.028806108,-0.0021455823,-0.026855567,0.011504581,-0.0031276155,
-0.039553237,0.026067614,0.14517949,-0.084645929,-0.0094548712,0.034096616,0.0075621642,-0.043193966,0.022974294,-0.051282608,0.0071137999,0.09136536,-0.051564493,0.060572485,
-0.00028639416,0.0025865286,0.0020682829,-0.0060750981,0.0041470363,-0.0013719448,0.0017036223,-0.0028701108,0.0010701943,-0.0046101396,-0.0019076858,-0.0007590867,-0.0033468075,-0.0039290366,
-0.0013193428,-0.007628378,0.00014463592,-0.0077409881,0.0011605165,-0.0001026268,-0.0025293555,-0.0016549373,0.0074769895,-0.00024057371,-0.0040829129,-0.0012550651,-0.0067090537,0.0046295448,
-0.0066017429,0.0027137834,-0.0061125852,0.0014541896,-0.0029557578,0.00113395,-0.0040670609,0.005485904,-0.0014664065,0.0041382945,0.00046942115,-0.0028732424,0.00051074949,0.011814154,
0.0010173828,-0.00038182408,0.0059353379,0.0019712579,0.003420385,-0.0016683116,0.00024835959,-0.0058650871,0.00045668097,-0.0024882344,0.00022106641,0.0065472355,0.0020652025,-0.003552482,
-0.0027337223,-0.0026591485,0.00045879051,0.005648942,-0.0040180052,-7.1814687e-06,-7.227369e-07,9.3361582e-05,-0.00062268143,0.0023516039,0.00031535992,-0.00096814303,-0.0001003007,0.0018949235,
-0.0041861049,0.0012726026,0.011409466,-0.0026903128,-0.0055041584,0.00053431905,-0.00046187889,-0.0072216181,0.0012954055,-0.00068527748,-0.00076217088,0.0095113375,-0.0017121139,-0.006230045,
0.00596167,3.8042373e-05,-0.0093251291,-0.0015935021,0.00073646746,0.001228472,0.0014435892,0.0096765172,-0.00023465805,0.00095406196,-0.0031456411,-0.0043846232,0.0020262118,-0.00040260041,
0.0030837372,-0.0013053986,0.00019254217,-0.0021944712,-0.00033528295,0.0011292935,0.00012768554,0.0014319168,0.00099252261,0.0019742309,0.0016826701,-0.0030708322,0.0016748553,-0.00018458827,
0.00066976294,0.00091537141,6.2703861e-05,4.2114748e-06,-0.0052685371,0.002148283,-0.0024199099,0.0079679121,0.0011528298,0.0033096029,-0.0032818831,0.0067505518,0.010629543,0.0024449672,
-0.0019086957,0.0015152091,-0.0082783762,-0.0015640536,0.0060526095,-0.001132567,0.00099270018,-0.0018452536,-0.0005460795,-0.0034964484,-0.0031436805,-0.0042276402,0.0057152039,0.0004754524,
0.0020213483,-0.0027319349,0.0012978682,0.0089151268,-0.010678159,-0.0012107131,-0.00020393896,0.0065416885,-0.0030516202,0.0038691758,0.012027625,0.0018817646,0.0085513718,-0.003029701,
-0.0023594912,-0.0026896461,0.004579287,-0.0021280228,-0.012623478,-9.0122869e-06,-0.0024471816,-0.005077428,0.00085352104,0.0059507202,-4.1074168e-05,0.0087488846,-0.0025546111,0.0049007747,
-0.0012041398,-0.0011769504,-0.0046072968,-0.0037136376,0.0035799369,-8.4609867e-05,0.0014878971,-4.7283589e-05,0.00086381278,-0.0018680872,0.0021643841,-0.0039733603,0.00025037197,-0.0023622816,
0.00035037766,-0.0021462812,0.0020455643,-0.0016642046,0.0016080887,6.7086065e-05,0.00018184358,-0.0017948695,-0.00089588589,0.0005648305,0.0025514104,0.0005244272,-2.8125959e-05,0.0023959744,
-0.03291177,-0.014629947,0.043971725,0.10590667,-0.036729044,-0.0020517458,-0.014603133,-0.021982582,0.00974936,-0.01354673,-0.017547223,0.060404958,-0.01384898,-0.003414307,
-0.020277613,-0.0015778636,-0.040655999,-0.055659741,-0.051110775,-0.023135966,-0.018958509,0.021690789,-0.0093214298,0.043762352,0.014080543,-0.080572682,0.01963165,-0.032822113,
-0.032692917,0.0075530565,0.0063992136,-0.020522973,0.0044328114,0.036780138,-0.011656938,0.0014504739,0.0021203838,0.0042654135,-0.049914591,-0.012210688,0.015114024,-0.0079340298,
-0.00056509559,0.0031568295,0.012234187,0.02122231,0.0051223286,-0.0080324853,-0.012230309,0.0016179563,-0.0036862485,-0.016060124,-0.0091425849,0.0023405647,0.0028254885,0.053905497,
0.024103426,-0.027681594,-0.018443034,-0.047880098,-0.061914476,0.0070514713,-0.0091421605,0.018440965,0.0095377885,0.050372907,-0.0040214791,-0.060833215,0.015894172,-0.052836628,
-0.029079582,-0.014188424,-0.012883773,0.10509719,-0.05984559,-0.028750038,0.0085830223,-0.020946632,-0.0079654067,0.027752595,0.01034399,-0.082105885,0.025886606,-0.13431332,
0.029525722,-0.032476905,-0.032420322,0.030616435,0.057035497,0.013225632,-0.006723877,0.010760687,0.0033621122,0.06472255,0.00365957,-0.059186694,0.037755453,0.063424955,
-0.036303524,-0.033736185,0.0041996439,0.053663873,-0.031621935,-0.0079566922,0.009123463,0.021037207,-0.0034879791,0.019845404,-0.0011275916,0.041132632,0.052330175,0.0034399884,
-0.006389596,0.0029851045,-0.1000198,-0.12160852,0.071640024,-0.03034161,-0.02554266,-0.069369435,-0.021778466,-0.054514,0.004258805,0.018452366,0.00040395067,0.024790022,
-0.013412386,0.010474693,-0.025499342,-0.028215143,-0.030975163,-0.0086719789,-0.013420798,-0.058036444,0.01008726,0.028547336,-0.014986196,0.02919986,0.050359079,0.062184992,
-0.033643238,-0.028635662,0.018599897,0.056732793,0.031663114,-0.026892132,-0.0067118859,0.038493074,-0.0042984602,0.0019950029,0.0058535867,-0.039793432,0.047458741,0.097874253,
-0.028326623,0.016483298,-0.0010447645,-0.0042118222,-0.0020184647,0.038597944,-0.010955284,-0.0067669047,0.0040073543,0.032601399,-0.016233746,-0.040061289,0.063456821,0.049922453,
0.018745815,0.024217993,-0.013546943,-0.0029074114,-0.032666641,-0.0098159284,-0.0007195736,0.0060740521,-0.0055560699,0.011320667,-0.029624686,0.0091335267,-0.025005353,-0.0087570654,
0.014137583,-0.028136506,0.067382859,-0.014493225,0.023073706,-0.0072209012,-0.00084006088,-0.019181683,-0.0088681634,-0.020746876,0.049997428,0.065378362,0.001343775,0.049077012,
-0.01472738,-0.044571317,0.02811161,-0.070195125,-0.027397714,-0.00031756576,-2.1282543e-05,0.024654507,-0.030469081,0.0098982481,-0.0024621699,0.011006396,-0.025427643,-0.03808674,
0.35013295,0.30976924,-0.2826914,-0.28498023,0.27886289,-0.080023892,0.023667089,-0.049991131,-0.066035579,-0.021398907,-0.32728424,-0.11965002,-0.59033019,-0.32323422,
0.0022229749,0.001244211,0.0061201554,-0.0032477551,0.0045503394,3.0197934e-05,0.0013199093,-0.0055523902,0.00015588659,-0.00038830388,-0.0043302377,-0.0086192978,-0.0024674389,4.8296794e-05,
-0.2754337,-0.21231133,-0.46710891,0.64330267,0.43539211,-0.040165424,-0.2083557,-0.041918917,-0.12725407,0.15409871,-0.013883957,-0.49344567,0.2756171,0.50146125,
-0.01011712,0.0016581207,-0.005362817,0.017382689,0.00023173715,0.010730104,-0.0094776989,-0.0073122463,0.00096482073,0.0005645346,0.02449335,0.0062635627,-0.0057706089,0.0074866109,
0.00069719238,0.0064908074,-0.043767471,0.013569803,-0.023861168,-0.0023176656,0.0010577348,0.0094224677,-0.00063230914,0.011940736,-0.0024868634,-0.020442586,0.010766754,-0.023623919,
0.0031764839,-0.0061725924,0.0037542931,0.00027021805,0.0087882612,-0.013242663,0.0035738386,-0.0034990185,-0.0004513047,-0.01123541,0.0036116663,0.0012207181,0.0033583012,-0.0027709698,
0.083655405,0.044430362,-0.34826247,0.28050203,0.020132365,0.014786135,0.037367911,-0.050754932,0.062723792,0.073872391,-0.023328547,-0.32667363,0.22983584,0.03001897,
0.073277626,-0.19989435,-0.10043612,0.052118648,-0.12525206,-0.1055952,0.10203314,0.12848803,0.011712636,0.073292428,-0.043449045,0.020535821,0.18965136,0.27872186,
0.41350512,0.44704714,0.20198356,0.069050128,0.40279355,0.39773055,0.01788226,0.55409867,0.29780242,0.0804498,0.23970281,-0.8101328,0.72027319,0.66101452,
0.007096937,0.0074806475,-0.01645803,0.10032556,-0.044335842,0.017492251,-0.017599544,-0.019586659,0.022413624,0.049809852,0.025627944,0.037550049,-0.058205904,-0.016924207,
-0.00039631483,0.052211123,-0.022123716,-0.014248103,0.0097179777,0.15853239,-0.019761272,-0.086437722,0.053298217,-0.033699777,-0.20214345,0.084167757,-0.11498869,0.087570824,
0.034018983,0.046548127,-0.10389001,0.028660353,0.018971689,0.022146354,-0.0032835336,0.022123306,-0.0010432563,0.026900247,-0.044194991,-0.10825134,-0.034349431,-0.077969646,
0.00069463854,0.10863241,0.010102104,-0.050386679,0.036605464,0.010733291,-0.027717687,-0.023767714,-0.0054406174,-0.048209723,-0.067266302,0.15935377,0.065746937,0.013516233,
0.006871293,-0.08028006,-0.11762239,-0.07589115,-0.028564795,0.021307773,-0.010904563,-0.0071439752,0.016355875,0.0095588263,0.031238373,-0.15532488,0.023381643,-0.021558581,
-0.012147961,-0.0024027305,0.072571829,-0.1491315,0.081385298,0.0095764149,-0.028252325,-0.045276679,0.012000891,0.0096212953,-0.017017073,0.071387728,-0.12893306,0.074034413,
0.056492506,-0.016888475,-0.055265296,0.013302406,-0.053403052,0.0056522727,0.034250125,0.045183356,0.012527846,0.024006459,-0.020869365,-0.065276757,0.091096929,-0.089004199,
-0.021729516,-0.020553933,-0.059679246,-0.029770821,-0.0063206228,-0.018930699,0.019355299,0.015639,0.0016948512,0.021227681,-0.019417162,-0.025974924,-0.021505617,0.012454856,
0.019391785,0.079956933,0.072572108,0.097641965,-0.035413253,-0.006763894,-0.024196966,-0.02081402,0.010398722,0.0081056539,0.063996585,0.010959308,0.03704374,0.078595829,
-0.087293216,-0.10712273,0.091226528,-0.046962377,0.078784264,-0.016238177,0.015022887,-0.033630615,0.0037956712,-0.038885736,0.079705349,0.1302421,-0.10525944,0.032218048,
0.06680647,0.19567494,-0.070487656,0.15692787,-0.030832509,0.022429117,-0.04506566,0.045319408,-0.047360559,0.11244135,-0.02886268,0.073854507,0.041897059,-0.16317308,
-0.07382354,0.097904492,0.13496514,-0.10762002,0.04937779,0.035518572,-0.041243336,-0.093441019,-0.025530377,-0.061830988,-0.10750927,0.15834018,-0.13818481,0.025125299,
0.067411508,0.052437008,-0.13288746,-0.066515301,-0.009509626,0.0025129991,-0.0017477721,0.032469069,0.0050144437,0.018312225,-0.067622725,-0.019698358,-0.044245312,-0.037032452,
-0.069362134,0.0077451172,0.1596891,0.026496972,0.0029658448,0.029915188,-0.031928703,-0.057592636,-0.019985371,-0.047180652,0.050747966,0.0096482333,0.018277278,-0.0019982264,
-0.0036540684,0.00094492952,-0.0040302881,-0.0064534407,-0.0062024665,0.0038351876,-0.0018183227,-0.0029546084,-0.00069796316,4.019789e-05,0.00018119524,0.0083935381,-0.0043401383,4.2517521e-06,
-0.004460836,-0.0021905578,-0.0062044415,-0.0088215044,-0.0050720606,0.0039749318,-0.0021983791,-0.0029492597,0.00028127105,-0.00063811711,0.0075105361,-0.00078964287,-0.010418151,0.0012467643,
-0.0013536272,-0.0005404538,0.00061391485,0.004283366,-0.0036803563,-0.00093110408,-0.00093225675,0.0034230317,0.00035590311,0.00010076602,0.0037359809,-0.00257857,0.0068696349,0.001068175,
-0.00065170839,0.0026384141,-0.0016420719,0.0036751029,0.0036729752,-0.00034902318,-0.00031040523,-0.0011399615,0.00098687011,0.00069580249,-0.00037829705,0.00035762618,-0.0016430333,-0.00097149259,
4.4874344e-05,0.0021296968,0.0012641745,-0.0033113397,0.0029854027,-0.00032108638,-0.0021385085,0.00057855473,-0.00048855604,-0.00046093563,0.0011516787,0.0017044738,-0.0017193062,0.0028747678,
0.0019784519,-0.0047107931,0.0092896822,-0.0030062451,0.0054213811,0.0020866023,0.00021259652,-0.0052992422,-0.00068845071,0.0034291978,-0.00094143215,0.0065684769,-0.0027452074,0.00513804,
-0.003314917,-0.0026840677,-0.0018071901,0.0032460115,-0.0033005368,-0.0007186916,-0.00060656495,-0.00051512005,-0.0011422278,-0.002664163,0.0034833882,-0.00031608982,0.0092250499,-0.0027962831,
0.0010125629,-0.00096480169,0.0043036527,0.0035632583,0.0012288292,-0.0033864784,0.0018511305,-0.0010516473,-0.0007946299,-0.00095640725,0.0038097956,0.0048339645,0.0020010981,0.00081074479,
-0.00066448894,-0.0045423081,-0.0038975567,-0.0062691509,0.0023885576,-0.0036563692,-0.00046912526,0.0010523579,0.00091054395,-0.00061080346,-0.00033809028,-0.00023296401,-0.0071855506,-0.00019184215,
-0.00097904357,-0.001374299,-0.0044602581,0.0058009158,-0.0039963172,0.0040369569,-0.00092715033,0.0013912771,0.001124836,0.0020346964,-0.0014547238,0.00062449469,0.01206561,-0.00099331504,
0.0044922877,-0.0069262954,-0.00063731299,0.0070495741,-0.0011455872,0.00097447351,-0.0011132043,0.000733655,8.4501853e-05,0.0011361553,0.0068449305,0.0059505152,0.0091065055,0.0024992987,
-0.0015316681,-0.0035007378,0.0019647961,-0.0033133321,0.0020036005,-0.0014385703,0.00058801501,-0.0061876175,-0.00014523665,-0.0031336771,0.00059711669,0.0044238144,-0.0057352932,0.0028973922,
-0.0033602816,0.0016239519,-0.0026696737,-0.00058243444,-0.00041554747,-0.0012899051,0.00042445693,-0.00079324832,-0.00099198455,-0.0027748226,0.00015721403,0.00011454592,-0.0049584857,-0.0031101581,
-0.0039715382,-0.0033621309,-0.00059907342,0.004052958,0.0015138332,-0.00039121409,0.00034321017,-0.0020267051,-0.00042860409,-0.0018699165,0.0015481514,-0.0011658798,0.0017910208,0.00042085359,
-0.023300312,0.062018567,-0.10387018,-0.10166724,-0.03634146,-0.021593861,0.020506638,0.0067208929,-0.00070679148,0.0012171187,-0.0025580327,-0.10010514,-0.08349716,-0.037578209,
-0.006159738,-0.024980334,-0.036106687,-0.0053680012,0.0527407,-0.018363516,0.00057479789,-0.022760346,-0.00043877878,-0.009442875,0.035189545,-0.0034105315,-0.042346537,-0.033474763,
0.0094408767,0.054100484,-0.014706728,0.0065266726,-0.0068639018,0.0077392226,-0.010656253,0.017319914,0.0072290695,0.019181844,-0.015539076,0.012208773,0.064876,-0.0052017585,
-0.0024782815,0.087737348,0.012062917,-0.0080342771,0.021300223,0.026152139,-0.0045703279,0.011713764,0.016774693,0.0059535509,-0.057895787,0.062957417,0.012007487,0.028024222,
-0.04684661,-0.021912005,0.0070602396,-0.033147329,-0.015726069,0.019004001,-0.0072458643,-0.044185175,0.018601777,-0.043487992,0.024452604,-0.019147079,-0.025220852,-0.0017806903,
-0.012562905,-0.081706428,-0.051659584,0.007827084,-0.03866527,-0.00024939497,0.005682008,-0.040718823,-0.0079438666,-0.076188621,0.011645689,0.0095933187,-0.017279337,-0.028589304,
-0.016248975,0.0052252444,0.040818202,-0.038078575,0.037699583,0.019096635,-0.042653288,-0.021187031,-0.025227779,0.053899522,0.046164371,0.03297619,-0.08375285,0.061099493,
-0.0020222285,0.045023574,-0.04785385,0.030292419,0.02558245,-0.011848633,0.0041124827,0.0019610855,-0.0078547553,0.036569747,-0.028759894,0.077711702,-0.03256447,0.033737839,
-0.05794814,0.015562845,0.19232404,0.0622666,-0.03770504,-0.013957846,0.05574365,-0.06978666,0.014914318,-0.013710605,0.046385756,0.020671177,-0.017254418,0.0098808296,
-0.045773634,-0.057643912,0.032210538,-0.076370927,0.074710565,-0.010104678,-0.045292647,-0.056899966,-0.019075659,-0.079301955,0.013616738,0.099961273,0.074613489,-0.0058442653,
0.061508937,-0.0045237198,-0.031625698,-0.035008486,0.029416409,0.02347385,0.010606384,0.029308907,0.024193853,-0.023126805,-0.04916795,0.027963051,-0.041877347,-0.037508965,
-0.030421831,0.021047485,0.038761774,-0.044632849,0.034938226,-0.012031062,-0.0020526244,-0.022801208,-0.0021154762,-0.011369935,-0.023762347,0.016931722,0.0062842666,0.013938241,
0.023336666,0.033029899,-0.014013722,-0.018383521,0.0027584019,0.0010138329,0.010698764,0.027342977,-0.006709887,0.01750603,-0.060268423,0.021986987,-0.039713957,-0.048206871,
0.013204141,0.012903846,0.0542085,0.09599533,0.006168089,0.025061057,-0.01919535,0.0044335145,-0.00090710901,0.016378906,0.015281047,0.014927671,0.059545358,-6.4673708e-05,
-0.0070624275,-0.037993529,-0.13645236,0.21790246,-0.059834893,0.024474008,-0.039386366,0.050293648,-0.029701276,0.031581482,0.012788754,-0.12938247,0.17307715,0.0080747616,
-0.084017752,-0.52539769,0.064828139,0.2470846,-0.62688017,-0.054862126,0.0086742388,-0.16060129,-0.025822367,0.28536852,-0.018190746,-0.21312319,-0.39941257,1.1206996,
0.0021671877,0.011130722,-0.0056167565,-0.01128427,0.0024552634,0.0080328044,-0.010300411,0.0073458219,-0.0073723195,0.016268497,-0.010890908,-0.0019488121,0.0050666702,-0.002411916,
0.42933661,0.40767422,0.19832513,0.031325571,0.40337924,0.39553391,0.019294728,0.55292464,0.30479444,0.073549378,0.24179538,-0.80087914,0.71584783,0.66523346,
-0.019236529,-0.0091946292,0.023034988,0.012909241,-0.011176876,0.0036691496,0.0037242033,-0.0023929091,0.00113464,0.0092305877,0.014093448,-0.014970103,-0.027799592,0.016087287,
-0.0097179529,-0.00067862003,0.0041222835,0.026826216,-0.020283816,0.0040576463,0.0028113855,-0.01508074,0.0040422041,-0.0079519003,0.0013660421,-0.012186726,0.022235526,-0.0052162048,
0.0071712032,-0.0063921421,0.0012838675,0.0028146828,-0.00078454063,0.00049148036,0.00089632392,0.00063254317,-0.004180018,-0.0045713262,0.0025976475,0.00093583899,0.0045104018,-0.0086164572,
0.07137238,0.086413214,0.16566177,0.0902843,-0.20276844,0.04257144,0.042417896,0.032715766,0.073166426,-0.01134123,0.10732361,0.072136348,0.16738131,-0.026010397,
0.10573014,-0.08075136,-0.14122297,-0.0059156232,-0.037977418,-0.0087079457,-0.072939618,-0.054035136,0.038842296,-0.18188473,0.097774302,0.024243358,0.35347908,-0.021416588,
0.4812779,-0.54253195,-0.63214893,0.94574309,-1.2182075,-0.084066065,0.093317859,0.41902594,-0.30314826,0.44143422,-0.40830053,-0.1742827,0.35289355,-0.98981536,
-0.022121253,0.030747742,-0.041758699,-0.084415402,0.035027637,0.014900106,0.021556256,0.03949408,-0.00082754901,-0.063623998,-0.03145094,0.023354451,-0.064438802,-0.0021796558,
-0.12035875,-0.076275898,0.084409978,0.13795746,-0.034167783,-0.04206849,0.0083380315,0.025001554,-0.02869233,0.077902278,0.12270104,-0.15767081,-0.044130996,-0.0067259802,
0.081001118,0.034996485,0.0083966008,-0.036815912,0.051935687,0.0055641696,0.026340601,-0.0069270508,0.0089697628,-0.0079341763,-0.02108786,-0.041690616,-0.041889741,-0.039195879,
-0.020158757,-0.040461708,-0.052744604,0.13858534,-0.069075586,0.0023714373,0.014792438,0.041835981,0.0046215574,0.027642462,0.017577522,-0.078379671,0.0056013731,-0.0299141,
0.087396939,0.055049626,-0.0047181843,-0.027584325,0.04818917,0.0089283647,0.022647301,0.063036364,-0.0048155201,0.031446982,-0.075409208,0.034724727,0.0091669415,-0.036482705,
0.039489167,-0.007638683,0.0095869519,-0.0036235141,0.042837758,0.0073670797,0.0091555809,0.062745231,-0.013941893,0.018121066,0.0068029077,0.0034267786,0.0049265322,0.057505024,
-0.021230244,-0.0090912512,-0.01798135,0.032546618,-0.030995703,0.007314902,-0.004311012,-0.030390821,0.011114999,0.018881819,-0.00091381443,-0.020183296,0.025259734,0.0072163562,
-0.011536748,0.00658875,0.02623488,-0.0061724934,0.0068063984,-0.017747223,0.0055859085,-0.027782592,0.011172802,-0.028686238,0.015592938,-0.00067514733,0.010220065,-0.0091099869,
0.053889916,-0.040624554,0.043487758,-0.050905122,0.056730819,-0.013203795,0.013269277,-0.01955645,-0.020159206,0.031919261,-0.038280206,-0.047381827,-0.044405672,-0.02125424,
0.038370833,0.039474782,-0.065614216,-0.024238745,-0.039702877,0.016632737,-0.001152387,-0.020415344,-0.0038158058,0.035991195,-0.073679113,-0.044360315,-0.0036468794,-0.0084317535,
-0.043273644,-0.071615909,0.072253573,0.038987698,-0.066556613,0.014446809,0.044742889,-0.025800883,-5.5268444e-05,0.0064933195,0.14220693,-0.14724065,-0.13343639,0.044003142,
0.027006838,-0.018155165,0.030619282,0.016942938,0.052417424,-0.012709749,0.026104541,0.0074316757,-0.01119455,-0.02584179,-0.05091982,-0.0046395396,0.030706985,-0.10041924,
-0.013752816,-0.0086426299,0.032498792,0.011169387,0.033419782,-0.00966875,-0.012289552,-0.012520363,0.004245373,0.02372036,0.066062073,-0.00059972633,-0.090086113,0.10452779,
0.017800562,0.064181529,-0.018735053,-0.035991281,0.048466973,0.032290919,0.009924637,0.019836675,0.0027997433,-0.021559453,-0.13199394,0.045338482,0.0089173333,-0.092553613,
-0.0006401021,0.0026901663,0.0015960574,-0.0031089403,0.0044702921,-0.0012304922,0.00033617427,-0.00028807507,0.00060246747,0.00052826304,-0.00036652698,-0.0017331009,0.00070621115,-0.0005676238,
-0.0016218264,-0.0042791671,0.0089774606,0.0024781673,-0.0018240483,-0.0023108368,0.0012009612,0.0017976662,0.00023611578,0.0066730972,0.0058992015,-0.0063057357,-0.0053195046,-0.0020490397,
0.0019927936,-0.00096086288,-7.9879454e-05,0.0012465795,4.5555077e-05,0.00018270108,0.00022381842,-0.0011383531,0.00018679847,-0.0032700169,0.0014910973,-0.0034124868,0.00085723406,-0.0032239234,
-0.00074930209,-0.0032637955,-0.0019960214,-0.0032661233,-0.0004740186,0.00013070571,0.00028212719,0.0032202838,0.00018870966,0.0014048535,-0.00019381551,0.0019742699,0.00092282161,0.002503811,
0.0025265243,-0.0011654679,0.00036481046,0.0016658817,0.0006002618,-0.00021773463,0.00069048953,-5.001652e-05,0.00078033378,-0.0029948666,0.00076735791,-0.0021816443,-0.00026847064,-0.00092513132,
0.0030303566,1.6246717e-05,-0.00092516358,-0.0086059781,0.0037214821,-0.0020788636,-0.00041203831,0.0023319167,0.00050710823,0.0021164953,0.0014627534,0.001865253,-0.0092556714,0.0024797317,
-0.0016671703,0.0035679591,-0.0011104561,-0.0020174119,-0.0051519522,-0.0010486694,0.00049256841,-0.00098664593,0.0009316878,0.00046902135,-0.0026702056,-0.0016692039,-0.0066422908,-0.0047523873,
0.0033215258,-0.00038848509,5.5123827e-05,-0.0032216237,0.00033100884,0.0027709065,0.00082799378,0.00059452427,0.00039377492,-0.00010220039,-0.0011377441,-0.0019383913,-0.00049628474,-0.0014204733,
0.00022966761,-0.0025005057,-0.0038149516,-0.00044760131,-0.0024610681,1.3181395e-05,-0.0016625147,0.00075665132,-0.0010578912,-0.00081337943,0.00029986354,-0.0016787677,0.0036767804,-0.00083439915,
0.0033963995,0.0062396403,-0.00085980201,-0.0024758333,0.0029494377,-0.0017442786,0.0005866648,-0.00073234246,0.003373806,0.00029614247,-0.0014112638,0.00020424374,-0.0036631116,0.002138614,
-0.0060263014,-0.005704913,0.0059979765,0.0014142688,-0.0050959579,-0.0012275724,0.0018914679,-0.0019317819,0.00055506242,0.00047474734,0.001995731,-0.0026068151,-0.0081897491,-0.0018823779,
0.0031017412,-0.0043164385,0.0034471833,-0.0024128529,0.0023704402,-0.00052358161,0.00018547302,0.00081359171,-0.00089432626,-0.0015287514,0.0025941044,-0.00090710194,-0.0026586937,-0.0038254263,
-0.00059272489,0.00027180905,0.0013905759,-0.00081979531,-0.0038343933,0.00031187547,-0.00096568664,-0.00048662291,0.00049759917,0.0035276096,0.0011842898,0.00077386399,0.0015987416,0.0015276952,
0.0019289792,0.00036135008,0.0017049711,-0.0024867854,-0.0017560602,0.0011883531,-0.00043704555,0.0008539331,-0.00073582242,0.00048781008,-0.0015551352,-0.00011228523,-0.0021820794,-0.0021762625,
0.012979599,-0.069953186,0.0016063181,0.039247381,-0.019760254,-0.0010709655,0.0093563833,0.027488738,-0.027877398,-0.012083699,0.028117378,0.006720244,0.053280475,-0.035899443,
0.02982496,-0.014145985,-0.012832997,0.0036047488,-0.018149944,-0.0085729657,-0.010090852,0.019475182,-0.0068850684,0.0038444482,0.097434501,-0.097334615,-0.0005851077,-0.0023101903,
-0.025934587,-0.019303343,0.022428585,-0.029810991,0.035799507,0.0045856653,0.0016605682,-0.0030714167,-0.0019306793,-0.010629411,0.011147785,-0.0096347259,-0.044145606,0.04461372,
-0.016206164,-0.0057150005,-0.01910325,0.02816852,0.004185954,-0.00037732767,-0.00028828159,-0.014928501,-0.0073000949,-0.0054707648,-0.00097429701,-0.0014725362,-0.022283181,-0.028081258,
0.0021219118,0.016879628,-0.019749719,0.010532778,0.0020262289,0.0016699737,0.014257089,0.0013799861,-0.011896341,0.051503464,-0.0012583102,-0.050996768,-0.036440088,-0.025347708,
0.040405786,-0.027150373,-0.031344814,0.044151225,-0.022900803,-0.019545708,0.033270712,0.022736675,-0.010529246,0.069296794,0.030660951,-0.047701837,-0.0062566324,-0.033486697,
0.011749803,0.018396054,-0.024611282,0.10283623,-0.017136705,-0.013810723,0.0095645455,0.034729811,0.030723213,-0.051220675,-0.033202581,-0.015523858,0.097856445,-0.039943,
-0.001463133,-0.02230028,-0.011290736,0.0023979444,-0.047234013,0.018095117,-0.019419141,0.017707661,-0.001315627,-0.0040689067,0.027390664,-0.026386855,-0.0032133374,-0.018397144,
0.040928781,0.050439676,0.035557485,-0.064472971,0.052201249,0.046484581,-0.027841652,-0.041099662,-0.0028597488,-0.014703074,-0.00076804258,0.038637067,0.03960961,0.026889187,
-0.0028121629,0.071395681,0.038228816,0.055129617,0.0046358213,0.0037283265,0.021123169,-0.0098390819,0.021961482,-0.011067331,-0.036588439,0.0089649588,-0.02106509,0.019971777,
0.036973527,-0.12328455,0.040439904,-0.023351717,-0.025511231,-0.035478007,0.017877407,-0.029043788,-0.0049267576,-0.024593734,0.042415007,-0.014575885,-0.045984891,-0.015206908,
-0.023176202,-0.0096566697,0.0025123375,0.034708173,-0.034666474,-0.0097251832,0.0064470604,0.0071392798,-0.0012300502,0.0032458823,0.024115959,-0.022974317,-0.0076159331,-0.05170764,
0.0026943856,-0.002427685,-0.0023446267,0.031202999,-0.011824144,-0.0051951153,-0.0042416039,-0.016351458,0.0012616088,-0.0089760648,0.024981072,0.015736473,0.012676384,0.019606225,
-0.037586215,-0.0070531994,0.021489444,0.0012817697,-0.0088159718,0.010747852,-0.0091070438,-0.014969062,0.0057529408,-0.020446296,0.020769884,0.012441538,0.026143609,0.0064704051,
0.033179118,0.01566866,0.090877293,0.047086305,0.12312596,-0.053539048,0.011858033,-0.036157585,0.01378712,-0.041194026,-0.0067737273,0.06526239,0.018396297,0.13780109,
0.067136584,-0.01654811,-0.082297742,0.082375552,0.127822,0.12768026,-0.16504412,0.19973655,-0.096342415,0.15215363,-0.27177235,0.1474068,0.59248239,-0.036383929,
-0.014721483,-0.0034521355,-0.0020298738,0.0070972528,-0.012656592,-0.0044084834,0.00047277207,0.0026271465,0.0012714163,0.014934383,0.0015577795,0.0018567916,-0.0045462363,0.013131057,
0.48449443,-0.54017429,-0.65121656,1.030147,-1.2233358,-0.083308148,0.10115422,0.44521476,-0.30853423,0.46469746,-0.41913951,-0.17994231,0.42273541,-1.0039822,
-0.0055757304,-0.0025682041,0.0042662903,-0.00026672518,0.0019371149,0.0068625482,-0.0023756774,-0.0071111424,0.0048512434,-0.0037453925,0.0033872403,0.0052863848,0.012427149,0.0010769494,
0.0033004885,0.0006566138,-0.0068653198,-0.015212996,0.00039970812,-0.00059000631,0.0016538724,-0.00060931351,0.0007564983,-0.0017519448,0.0012093738,0.0021394145,-0.0080392879,-0.0053138381,
-0.00044248191,0.0014084972,0.0019549449,0.00077945642,-0.00040746152,-0.00022024026,-0.0020885995,0.0012536566,-0.0019660646,0.00022410613,-0.0026281838,0.0018460427,-0.0051474017,2.9096835e-06,
0.16418788,-0.067649167,-0.11881917,-0.064473628,-0.076943136,-0.066869613,0.043671041,0.055781874,-0.049954198,0.022440064,0.05146309,0.0066073427,-0.021529046,-0.073172053,
-0.0080060337,0.08797019,0.10545879,0.083811402,0.03010691,0.023965268,0.018587415,0.034001371,-0.025954768,0.088120873,-0.037052245,0.0076241384,-0.029431927,0.0058121878,
0.051457099,-0.12804096,0.028159793,-0.47503022,0.53182366,0.13691842,-0.075276768,0.680867,-0.10398598,0.18628631,0.10196287,-0.35397023,-0.21603074,0.49817533,
-0.084647063,0.037678944,0.090558252,-0.010639821,0.014405267,0.038115511,-0.014658323,-0.055879805,-0.0087235807,0.0075196414,-0.019819459,0.0354553,-0.050664931,0.016405321,
-0.032807353,-0.080136237,-0.10294607,0.027563905,-0.077446884,0.0049713269,0.017630447,-0.015115322,-0.050163113,-0.025875657,0.045842749,-0.095157048,0.088171003,-0.12144198,
0.012773696,0.0054262183,-0.037028097,-0.030190211,0.044828096,-0.020985883,-0.0029923585,-0.0098670248,-0.0090092535,-0.0049238158,-0.0007297179,-0.013791658,-0.020183165,0.014242163,
0.025432497,-0.01322426,-0.023565498,0.046982035,0.022505365,-0.027730087,0.0040836637,0.054857437,-0.003509687,0.00080437999,-0.0016856039,-0.051311811,0.019982906,-0.016742684,
0.013840913,-0.049157712,-0.0076095226,-0.04185274,-0.014966213,-0.013352463,-0.0053289343,-0.003095176,-0.014301514,-0.00038097202,0.027198886,0.029121366,0.018330596,0.0094375856,
-0.010919107,-0.017269046,0.034344107,0.041729415,-0.017832736,0.0090282084,-0.012260905,-0.023474023,0.0039015396,-0.016535285,-0.00031126402,0.032122109,0.0073009819,0.0071381932,
0.0012087585,0.010410088,0.05366807,0.030726879,0.017942217,0.036592921,-0.0079710543,-0.0083031743,0.0016689328,-0.015734306,-0.022951482,0.05123122,0.0022686773,0.014608588,
0.012109506,0.0037364705,-0.016922706,-0.012948389,-0.0013112524,-0.0078708621,-0.0097834566,0.025790683,0.00050711008,0.020016332,-0.0066326323,0.0082117322,-0.020683876,0.0065091642,
-0.12496198,-0.018810352,-0.011824321,-0.156827,-0.067967088,-0.019190318,-0.018796865,-0.052200432,-0.012314345,0.011542343,0.040632455,-0.0034162854,-0.11625479,0.090142591,
-0.042174868,0.033692749,0.059514279,0.067085008,-0.0029928654,-0.03273617,-0.020654007,-0.04973948,0.022684514,0.034719688,0.025800598,-0.024721406,0.031725802,0.01542476,
0.043825117,-0.016553477,-0.041252646,-0.0039474313,0.017079845,-0.011518161,-0.022405137,0.10587232,-0.0076096741,0.029355809,0.012439782,-0.030991378,0.009481919,-0.042455803,
0.0042475165,-0.026338763,0.011765145,0.0032720631,-0.023823669,-0.011191335,-0.0057463322,-0.0024503899,0.0080638437,-0.015657093,-0.0054683556,0.0072827001,0.035489191,-0.02353043,
-0.031185169,0.0065865835,0.021697673,0.044306399,-0.044942733,0.0059217168,0.0060912059,-0.02108277,0.0061235092,0.0037002167,-0.0051035584,-0.024168318,0.0051222081,-0.013022949,
-0.0043424263,-0.023511342,-0.058368427,-0.022591546,0.022292392,-0.012959744,0.0033443253,-0.044122496,0.0019414636,-0.024775555,0.0017754493,0.036914599,0.015988134,0.029216345,
-0.0033394331,0.0018327454,0.0012494074,-0.0034079203,-0.0026503046,0.00084263767,-0.0015072781,0.00042528487,0.000607236,0.0027491327,-0.00030014998,-0.0022309594,-0.0030252851,0.0022613114,
-0.00072453523,0.0031800806,0.0024323998,0.0005186145,-0.0005430634,0.00016763775,-0.0010453933,-0.0021885777,-5.1373674e-05,0.00022167225,0.0020759137,0.002574143,0.0056199345,0.00078949259,
0.0018976488,0.0011996086,1.9736872e-05,-0.0013514739,0.0025568635,0.00085506431,-0.0010128932,-7.3321647e-05,0.00014685908,-0.00029574711,-0.00075761917,0.0020145108,-0.00089289425,0.00014053557,
-0.0011403876,9.2524055e-05,-0.00048099874,-0.00042045438,0.00042419921,0.00010771686,-0.00040601115,-0.00084061003,0.00034649613,-0.00041251549,0.00012379249,-9.7300373e-05,0.00068535772,0.0030609703,
0.0013709594,-0.00052439272,-0.001541352,0.0018105084,-0.00022162627,-0.00029363068,-0.00062773639,0.0010276023,-1.1484045e-05,0.0019834509,0.00033626281,-0.0022025261,0.0014368733,-0.0015342589,
0.003010013,-0.001166331,-0.0028342779,0.0053591506,-0.0039067722,0.00021668049,0.0018965914,0.0039724034,-0.0012543087,0.0017633241,-0.0013296139,-0.0024785248,0.0046380778,-0.00096494332,
-0.00081023207,0.0036111265,0.00057951268,-0.0058419811,0.0014003603,0.0015130224,-0.0006094634,0.0027721395,-0.00013905618,0.0014251362,-0.00082973638,0.0015751533,-0.0046721894,0.0011650848,
0.0014535925,0.0021172294,0.001539444,-0.00094237403,0.0025746839,0.0020541912,-0.00052282615,-0.00027220591,-0.00062115991,0.00041012272,-0.0014931442,0.0020288232,0.00096198837,0.0024041268,
-0.001207073,-0.0011746179,-0.0021498688,0.00022534517,-0.0015784022,0.00020553977,-0.0023558664,0.0038386964,0.00089157011,0.0014098405,0.00074385942,-0.0033095993,0.0037063318,-0.00022288849,
-0.0031846133,-0.00086353281,-0.0013822113,-0.0016978413,-0.0020380228,-0.00038579051,0.00042251556,-0.0042009736,-0.00060397003,-0.00039653159,0.0011018145,-0.0015879847,-0.0014842646,-0.0026625548,
-0.002227575,-0.0036663365,-0.0054706335,-0.0029742044,-0.00050959062,0.00017646137,0.0010152116,-0.0025220603,-4.7676338e-06,-0.00089275793,-0.00093729537,-0.0037534911,-0.00062993335,-0.00080391832,
-0.0005883039,-7.4876364e-06,0.0010380181,0.0010119818,0.0012634634,0.0016779663,-0.00083927272,-0.00018950818,0.00060304184,-0.0018529229,-0.0002906538,0.0011928987,0.0021923645,0.0010321875,
-0.00080838416,-0.00023080182,-0.0030228655,0.00051822056,0.00043718498,-0.00027659711,0.0006018974,0.00085803222,-0.00045069178,0.0013127737,0.0012360183,-0.0019120151,5.4230177e-05,0.0011826025,
-0.0028196403,-0.00050540467,0.0023128665,0.00012465887,0.00095520762,0.00084868792,-0.00082532551,-0.0028199942,0.00070196638,-0.0014831738,0.00084625118,0.0031780725,-0.00036657459,-0.0011010169,
0.0055510003,-0.041078822,-0.063787144,-0.013188298,0.0097490648,-0.044142602,0.02181192,0.0022814444,-0.0057115712,-0.028507433,0.002757437,-0.025551238,-0.0012465757,-0.036845191,
-0.032227951,0.023383316,0.035734774,0.024232327,-0.022064447,-0.0090206022,0.002352543,-0.019705348,-0.0089359603,0.02887141,-0.006496667,-0.0025968068,-0.015005265,0.027082479,
-0.011526245,-0.028591555,0.015027712,0.0069063023,-0.034328778,-0.0045666639,0.0012717181,-0.0091758318,-0.011936741,-0.01598197,0.0095727889,0.0088224135,-0.0026288837,-0.024097276,
0.0086938313,-0.0070478249,0.0037155056,0.021438485,-0.037571922,0.015221879,-7.3701402e-05,0.01686788,0.00072840398,0.012099307,-0.014178423,0.0070225231,0.01036211,-0.021616611,
0.011176159,-0.00078788131,0.0010614602,0.026872422,-0.0013925403,0.0062474986,0.00037745287,0.0079195085,0.00011680708,-0.012719384,0.0033658038,-0.0063139541,0.036675344,-0.0056486372,
0.024745538,0.022464452,0.0056782884,0.026025367,0.023397951,-0.010143818,0.019439064,0.019326588,-0.0069467645,0.015725545,-0.021129301,-0.021606965,0.037963271,0.0049898527,
0.016905483,0.016765245,0.031738606,-0.044655745,0.06719238,-0.014238036,-0.0039908388,0.049988731,-0.012418081,0.0075803901,-0.0034052678,-0.048543701,-0.047360342,0.022003682,
0.0088006566,-0.0079450861,-0.0067692685,0.010265393,-0.01883112,-0.006733824,0.0087010275,0.0021810483,-0.002018956,0.0063062434,-0.0048371223,-0.023518498,0.011580716,-0.0035668074,
-0.055817514,0.0029114988,0.063888561,-0.076110445,0.04672948,0.0099779017,-0.0017141539,-0.01765332,0.020130706,-0.019654559,0.034183002,0.077276008,-0.015261605,0.049838981,
-0.012887739,-0.050319365,0.0054168437,-0.00644022,0.0014948637,-0.0029821068,-0.0063417599,-0.022679867,-0.0091128369,0.0041501749,0.063788999,-0.024091658,0.01670336,-0.022892195,
0.015100765,-0.003184629,0.039081405,0.039981271,0.0075882986,-0.017424251,0.010515964,0.029696042,-0.0031748656,0.016823702,0.00081902892,0.017561636,-0.00072513935,0.030239543,
0.0082781398,0.0061323275,-0.022177046,0.00067467678,0.012465701,-0.003739089,0.0044426507,0.004485227,0.0033803846,0.0079685829,0.02749349,-0.042518655,-0.010890444,0.014980025,
0.0012731192,0.008503431,0.0025151369,-0.012926678,0.003026792,-0.009405687,0.010237375,-0.0016181642,-0.00020776645,-0.0014762436,-0.0095960229,0.0034113962,-0.03821894,0.0095083433,
0.041412321,-0.010872197,-0.015239626,-0.053645482,-0.0099001798,-0.020821484,0.0047803921,0.0038624243,0.0051640919,-0.0067926793,-0.00044002877,0.0067963205,-0.0074496917,-0.025556575,
0.0014073056,0.0088717143,-0.017854231,0.045610498,0.13245713,0.0017912838,-0.034111117,0.0062837631,0.01810585,-0.015827656,-0.0037916007,0.0091380766,0.068954507,0.098548074,
0.074621343,-0.14839696,0.29081054,-0.18943127,0.061715686,0.082898469,-0.021537447,-0.032902088,0.13267189,-0.24581819,0.17514651,0.26434461,0.36614709,-0.025641817,
0.0049348156,0.00066859841,-0.0048094962,-0.0029419886,-0.0012557825,0.00046385291,0.00052665102,0.0041974462,0.0031231757,0.0016958556,-0.00033259586,0.0010132078,0.0082439055,0.0019922874,
0.05817865,-0.12888203,0.039693896,-0.46050891,0.51360288,0.13899294,-0.071633989,0.68446703,-0.10507203,0.19659796,0.093238549,-0.3533964,-0.20926924,0.48335241,
-0.0047253926,-0.00042506256,0.001754727,0.01582976,-0.014764143,-0.0026488743,-0.00043467603,-0.020214786,-0.0027804324,-0.005639305,-0.009367701,-0.003156362,0.007024914,-0.028460043,
0.0028982638,0.0064836822,0.010876217,0.010656017,0.0012911886,0.00076604895,-0.0054995806,0.016211317,0.0070294799,-0.0029178286,0.0045131939,-0.0085545065,0.0050686718,-8.2444405e-07,
-0.00039237165,0.0018026292,0.0037640954,-0.0059333755,0.00078523467,-0.0065346888,-0.00068130472,-0.013272011,-0.0016457196,-0.0013117402,0.0047854497,0.0015879298,-0.0026399335,-0.0039119085,
-0.14679733,0.17233083,0.11865248,0.25016461,-0.095730632,-0.08852619,0.062162422,-0.11631955,0.026205079,0.045378125,-0.078026164,0.057358934,-0.051561364,0.17335116,
-0.1780491,0.032492606,-0.23418392,0.012310054,0.009562507,-0.044053784,0.00029242992,-0.2370213,-0.016517253,-0.065364132,0.083977366,-0.078902428,-0.11857864,0.032560752,
-0.93040807,0.044962947,0.43038509,0.39742591,-0.57980776,0.1847507,-0.30113825,-0.39862042,-0.095146438,0.16726266,0.022121916,0.39872795,-0.24737903,0.26954455,
0.0090029078,-0.10426186,-0.055055954,-0.028022268,0.080153196,0.0013853599,-0.051399506,-0.048681933,0.013396946,-0.010146769,0.010256995,-0.10381777,0.023920339,0.012527326,
0.12944118,-0.045826617,-0.11383522,0.091353796,-0.1671737,-0.046519929,0.14399444,0.19326998,-0.054460204,0.0052267815,0.048454485,-0.30536444,0.099952652,-0.093002901,
-0.0033987447,0.051813787,0.058135798,0.037538572,-0.055073403,0.026670218,0.0007645445,0.069239931,0.0045034872,0.044032364,-0.020056885,0.034093437,0.027970992,0.0619318,
0.03469607,0.019534721,-0.060026141,-0.013738107,0.053253094,-0.034115622,0.039166235,-0.0078509202,0.0075275583,-0.015503408,0.011261981,-0.074910944,0.072549635,-0.12673445,
-0.048641925,-0.023969607,0.119699,-0.037341694,-0.037346539,0.0073929938,0.0099621585,0.0006736307,0.018836955,-0.0095817847,0.045806219,0.036281944,0.014162366,-0.0086382208,
-0.018379516,0.01475566,0.057187041,-0.041972237,0.020431969,0.10704829,-0.02490215,-0.014938812,0.0088454921,-0.010182711,0.035285926,-0.02728942,0.064264975,-0.039100248,
0.047883473,-0.0088792083,0.030635646,-0.038140211,0.054362717,0.0018732423,0.000240718,0.086425368,-0.001142702,-0.0091602795,-0.031229412,-0.064412763,-0.00032001723,-0.015678371,
0.005860335,0.035172057,0.023682442,-0.01330788,0.01563265,8.0210291e-05,0.012383678,-0.048652966,-0.019422474,-0.016403692,0.0076462083,0.01370489,-0.035564674,-0.014421755,
-0.026010234,-0.064814781,-0.082684861,0.094105033,-0.013178066,-0.008117015,-0.0024097249,0.10545093,-0.050958738,0.0045730972,-0.0069665714,-0.12495338,0.15773735,-0.090137459,
-0.0062517319,0.044063019,-0.0041115902,-0.10591858,0.05482959,0.078978713,0.037588806,0.019311879,0.012972652,0.025319029,-0.095666863,-0.080167543,-0.078165964,0.063118089,
0.015979765,0.072627359,-0.079826917,-0.05544465,0.044200598,0.04891787,0.027530044,0.11860903,0.018384803,0.037780078,0.00050458922,-0.23186956,0.051195075,-0.057048798,
-0.0017686928,-0.030845586,0.02006565,-0.00042065611,0.095041357,0.018158107,0.016137642,0.0019991368,-0.02077026,-0.024677567,-0.012064245,-0.016623034,-0.02655447,-0.014874557,
0.030980342,0.041923158,-0.043752437,0.057482562,-0.10742633,0.013848628,-0.016379424,0.078509865,0.028838892,0.013643809,0.053291374,-0.085879373,0.036240213,0.019018011,
-0.018026216,0.0082883537,0.037661143,-0.041702863,0.043844324,0.01025815,-0.011197531,-0.031368292,-0.00038199012,-0.048485649,-0.018675478,0.010921172,-0.042009509,0.070227891,
-0.0012325286,-0.0044198891,-0.0040002792,-0.001489712,0.0017065843,0.00041978086,-1.2813223e-05,-0.00053171021,-0.0001194078,-0.0015799244,-0.0018661869,-0.0068836487,0.00078373145,0.0017173002,
0.004500765,-0.0043592084,0.010796556,0.0031317751,-0.0064844324,0.00045696232,0.0043485443,0.00039425098,0.0023150388,-0.0016194202,0.00044050661,0.00096411801,0.0059396764,-0.0079904206,
-0.0021221805,0.00095499242,0.0018623887,-0.0040491221,-0.00099087834,0.00029751888,-0.0011596627,0.00023234294,-0.0014961336,0.0015182109,0.00035718013,0.0032951714,-0.001911777,0.0034779292,
-0.0040729604,0.0032994131,0.0047850611,-0.0015791483,0.0032767516,0.0024531017,-0.00058231442,-0.0059471661,0.00062318601,-0.003676441,0.0025458112,0.0051294013,0.0021703101,0.0013955777,
0.00010408741,-0.0030538491,-0.0031302113,0.0020861561,5.7361636e-05,-0.00049979612,0.0017243679,0.0031136578,-0.00087388046,-0.00054020675,-0.00071162144,-0.00073109811,-0.0020251092,0.001196115,
0.0029588902,-0.0020907732,0.00088835648,0.001143244,-0.00014215946,0.001818493,0.0021954507,-8.0747697e-05,-0.00078399361,-0.0049414017,0.0014293801,0.0032641245,0.0059309269,0.0022338197,
0.00045103271,0.0049366405,0.00097305267,-0.0046157332,-0.0042122256,0.00059459995,-0.00083426861,0.0072118482,0.0016022692,0.0037421677,-0.0004923427,-0.0049158432,-0.0026152771,0.0029300114,
0.003994781,-0.00029320238,0.0059373733,-0.0018682162,0.0028750645,0.0002466975,0.0011032654,-0.0021101642,0.00053100421,0.0013873871,-0.00046673175,0.00378294,-0.0032516765,-0.00032447443,
-0.00054184663,-0.0012657178,0.00065031398,-0.0065425654,0.0027064321,0.0012551876,-2.9979382e-05,-0.0018594576,0.00030231095,-0.0018074404,-0.0012771547,0.002778871,-0.006925116,0.0019140552,
0.0037859161,0.00075669649,-0.0033890258,0.0067251557,-0.0033543834,0.0051947747,0.0019457389,0.0097986793,0.0023357122,0.0034694754,-0.00781091,-0.0072152439,0.0022811323,-0.00021164506,
-0.00039769825,0.0011815432,0.0023520984,0.01651545,-0.010431757,-0.0025418361,-0.00025287271,0.00080290764,-0.00055381663,0.0018813946,0.00067777196,0.004308383,0.0057983836,-0.0089551147,
-0.0028318043,-0.0027910598,0.0060537078,-0.0078926374,0.0033198436,0.00047775761,-0.0015628613,-0.0065730436,-0.0004873267,-0.0022612422,0.0035327814,0.0067487522,-0.002641003,0.0029675478,
-0.0029335782,0.0020313696,0.004299385,-0.0022131512,0.000719802,0.0014097269,-0.0024911548,-0.0036419307,7.7233502e-05,-0.0027590898,0.0037544965,0.00084068128,-0.00073609798,0.0030309013,
-0.0016873784,0.000540334,0.00082546851,0.0013194174,0.0011303662,0.0037771119,0.00073968209,-0.00052497704,-0.0010942879,0.0012884169,-9.7661323e-05,0.0016410982,0.0016993681,0.0025821505,
-0.099210469,-0.0026864547,0.018128037,0.057441071,0.028194962,0.0095513642,0.039452896,-0.12798215,0.0080008164,-0.041191292,0.01427129,0.016005776,0.037096253,-0.067960275,
-0.039284407,-0.015344242,-0.074856475,0.030296114,-0.035814406,-0.027751875,0.047372731,-0.0016940419,-0.0015025317,-0.014656973,-0.0266771,-0.031973701,-0.0198995,-0.024748971,
-0.0088278224,-0.024691124,-0.0043213365,0.030275789,-0.05742781,0.0069116576,0.014170695,0.017241371,-0.019185169,0.013674237,-0.019547758,-0.00013070061,0.0030481426,-0.011743305,
0.03752517,-0.030724422,-0.059398931,-0.022742103,-0.051853522,0.00040351703,0.0036058445,0.066780964,-0.0096160747,0.03011379,-0.016194228,-0.034995619,0.00074537212,-0.062545863,
-0.018300447,-0.0098369038,-0.063356539,0.011926446,-0.061793568,-0.014989013,-0.0051062473,0.066520448,-0.013983763,0.029468843,-0.02667117,-0.069160023,0.0045016504,-0.045472843,
-0.034508565,-0.024656255,0.037455197,0.0062515822,0.05759461,-0.0074203977,0.031450202,-0.074240918,-0.010686854,-0.038677959,-0.018093032,0.0083369636,-0.0092509141,-0.048209881,
-0.024736432,0.041229457,0.08636614,-0.02813684,0.13447995,0.050445422,0.022560529,0.0036416713,-0.0053025225,-0.0036222712,-0.018362248,0.042459228,0.021316188,0.041803931,
-0.0014553108,0.043762118,-0.02614773,-0.03423389,0.027863002,-0.016411199,-0.0054151137,-0.047347791,-0.0041335437,0.0063636248,0.015099342,0.0054980589,-0.0083666346,0.0043987111,
0.015778086,0.004363753,0.089173764,-0.12120899,0.058101605,0.012581824,0.0027965014,-0.064444673,0.031555057,0.011031573,0.042159011,0.063868938,-0.11361592,0.020109646,
-0.0034331672,0.02106029,0.066005878,-0.056271393,0.016398298,0.0007030749,-0.014700214,-0.0018730162,0.0040912833,-0.036536721,-0.020823304,0.084907596,-0.0080726449,0.057924611,
-0.0064053717,0.025725924,0.012411453,-0.088699303,0.062070313,0.048515456,-0.014649938,-0.011758694,0.025401617,-0.09298491,-0.020437207,-0.059796221,-0.019224445,-0.019419875,
0.018889941,0.011708286,-0.046557507,-0.0049535494,-0.033687889,-0.0080754345,0.01593545,0.08513603,-0.012731818,0.026115508,-0.045834821,-0.039478877,0.0020814852,-0.026120766,
-0.0017644231,-0.0070879368,-0.060084007,-0.0078265682,-0.035461379,-0.0092134402,0.0076771403,0.010441755,-0.0026018868,0.042817403,-0.01084079,-0.047017659,0.0011265275,-0.061161634,
-0.025581212,-0.031959009,-0.057332017,0.039267314,-0.036475637,0.014691188,-0.004512449,-0.017162257,0.011179576,0.0074116119,-0.016851145,-0.025139293,0.032270855,-0.021164297,
0.025670261,0.015740803,-0.024669723,0.028800091,-0.030358814,-0.018942876,-0.046687436,-0.0054708315,0.06931409,-0.02135722,-0.025614439,-0.019103199,0.039278996,0.046581464,
-0.075620655,-0.20268448,-0.062265367,0.16942853,0.72446516,-0.28441782,-0.018593568,-0.22035753,0.11372039,-0.32147929,0.20887011,0.59773161,0.08215458,0.46477113,
-0.0091822082,0.00088457535,-0.0075557346,0.011960266,0.00086106542,0.0016184437,0.00020537761,-0.0043081194,-0.0024634533,-0.0028152598,-0.0049307824,-0.0025322607,0.0042646271,0.0029643086,
-0.92602025,0.041660393,0.4555101,0.37216804,-0.53242839,0.18633741,-0.27704331,-0.40231001,-0.092481306,0.15528444,0.011546212,0.37537233,-0.23332108,0.24315965,
-0.0042203057,0.012835798,0.023424196,-0.018524805,-0.0026549142,0.0098531464,-0.0053683798,-0.0051861185,0.0031718679,-0.0081578125,-0.0042126283,0.005847672,-0.019125134,0.010788644,
0.00098014928,0.0064163765,0.022229813,0.0073004634,-0.0065391919,0.0033699664,0.0030629012,-0.030634379,0.0027355708,-0.002786289,0.0070724341,0.0087172818,-0.0053537222,-0.014011794,
0.0053237194,-0.0044574686,-0.0016688918,0.0035315048,0.0056793604,-0.0064693198,0.0039438803,0.00073727898,-0.0020707373,-0.00021757714,0.0049551426,0.0010745801,0.0087751876,-0.0047880882,
0.31459382,-0.0054267485,0.18758169,-0.04290432,-0.076656683,0.11791166,0.082037563,0.56472854,0.0057701431,0.11329963,-0.15243271,0.092584842,0.031217614,0.048856568,
0.020135886,-0.1324195,-0.0016867218,0.094319455,0.091745845,-0.03859053,0.0036109256,0.034242361,0.025613936,-0.023691114,0.081858759,0.019444538,0.052254795,0.014672817,
1.0251327,0.022512136,0.14544785,0.84041845,-0.090625937,0.074066007,0.21172911,0.25554478,0.1194701,0.11416922,0.093016256,0.072255311,0.62311851,-0.15485514,
0.1224605,0.092473168,-0.10006556,0.19108403,-0.065607349,0.021361925,0.060749365,0.071073759,-0.017632228,0.073271627,-0.086967073,0.00075272781,0.050252394,-0.081469397,
-0.066512176,0.21479146,-0.049052106,0.052033257,0.034511057,0.054597224,-0.04421649,-0.049945956,-0.025151885,0.030888442,-0.1089642,-0.091744395,-0.19216703,0.034400205,
0.038939732,0.0891412,0.017806608,0.022162687,0.0078017124,0.015603703,0.017887006,0.014290378,0.052463793,0.0021729114,-0.049132883,-0.033531129,0.0082507563,-0.10230843,
0.019788257,0.033786661,-0.013171567,0.0087238521,-0.020354068,0.036824394,0.0098579302,0.039230994,-0.037244039,0.025124512,-0.047851431,-0.080610182,-0.040390716,-0.019557946,
0.0071723196,0.030622435,0.010452758,-0.041955202,-0.023830732,-0.0069851957,-0.021413426,-0.033595416,0.041409898,-0.044120042,0.053042127,-0.028821885,-0.018581787,-0.019122869,
0.0060480896,0.016666209,-0.035987551,0.042276835,-0.0086852664,0.010685915,-0.015166871,0.01554493,-0.0072742097,0.02091489,-0.0063252044,-0.024239478,0.045700403,-0.057231862,
-0.00076488627,0.014914275,-0.0089535183,0.033372992,0.031674778,-0.023828907,-0.00027632629,-0.090583737,0.023152683,-0.025775608,-0.0074547318,0.0010797028,0.0068547399,0.0082354603,
-0.00081502375,-0.062841357,-0.02967617,0.018372018,0.027098296,-0.0022696275,-0.003024633,0.0051115231,0.0019071995,-0.0079155401,0.033971469,-0.0058927579,0.038333284,0.0098156637,
0.054848033,0.049622318,-0.023502819,-0.054695872,-0.01943419,0.026804234,-0.029495044,0.038208806,0.0089570222,-0.023031194,-0.0061362483,-0.037930289,-0.073497514,-0.037027273,
-0.15653604,0.039996088,0.11199634,-0.024631154,0.024270715,0.010452107,-0.019871277,-0.046322182,0.0040494013,-0.091208399,0.036395824,0.11936578,-0.036612974,0.14827117,
0.013514907,0.091359091,0.10422126,0.124352,-0.11020124,0.06787216,0.041476199,0.033599531,-0.020976785,-0.0095197398,-0.059591565,0.0045941094,0.024257136,-0.13531627,
0.065831453,0.036558972,0.022037351,-0.0262592,0.019697677,0.0093179763,0.0015223762,0.026356201,-0.009169195,0.00041008668,-0.052261169,0.03935411,0.013401964,-0.032095728,
-0.073055486,0.10297296,0.10599703,-0.033166259,0.039100824,0.037583216,-0.030959219,-0.086666027,0.024729727,-0.048680003,-0.017765188,0.064938575,0.028628538,0.023371157,
0.020602879,-0.024465443,-0.041484634,0.037605586,0.014701182,0.039932603,0.0040745893,-0.012369737,0.011845573,-0.015794296,-0.001407413,-0.014725722,0.033000088,0.011234252,
-0.0041590778,-0.0014107569,0.002052001,0.0040476769,-0.0062709021,0.0015142865,-0.00023834798,-0.0058254057,0.00085277226,-0.00052506067,0.00062556507,0.0070570457,0.0045259249,0.00043809594,
-0.0056104271,-0.001582472,-0.0010933955,0.00067518333,-0.00049529922,0.0015575529,-0.00097277255,-0.0043696531,-0.0012415593,0.00024677727,0.0014943106,-0.005728966,-0.0090769094,0.0041220902,
0.0046415527,0.0015456089,0.0011410548,0.0013467351,-0.0025834936,-0.0012424318,0.0020177215,0.0070043592,0.0016421601,0.0014652911,0.0012259405,0.00098171558,-0.0001685972,0.0028763246,
0.0011045264,0.00018799377,-0.0025851376,-0.0051874804,-0.0024419104,0.0009814742,-0.00097934056,0.0034648456,-0.00067438599,0.00016985511,0.0022621527,-0.0019484379,-0.0024524888,-0.0017945701,
0.0011257953,-0.00077196522,0.0018139214,-0.0021764119,0.0013462686,0.0011893196,0.00045982339,0.0014003497,-3.6731946e-06,-0.00091966287,0.00029402446,0.0025156652,-0.0017810517,-0.00018875823,
0.0042023513,-0.0050206073,-0.0005802038,-0.0054382202,-0.0033249184,0.0014203108,-0.00082239384,0.014795701,-0.0012851237,0.00081390576,-0.0024890312,0.0012995269,0.003369114,-0.002411471,
-0.0024114701,0.0057530951,0.0031092101,-0.0010436354,-0.0022921641,-0.00085122015,-0.00016165383,-0.01117574,0.003293444,-0.0019342583,0.0018959456,0.0014867568,-0.0035789516,-0.0018269486,
0.00042725957,-0.00086819802,0.0014729058,0.0022192644,-0.0012194313,-0.0011404685,0.001493397,0.00176691,-0.00010447874,0.0011906429,0.0012497282,0.0014516302,0.0016842012,0.0014741899,
0.0036649379,0.0024855576,0.0022603637,0.0044137567,0.00014077729,-0.00018887848,0.00062618835,0.0017898239,-0.001165789,0.00025908639,-4.7468998e-05,0.001110428,0.0002226762,-0.0031640049,
-0.0072574217,0.0014637438,-0.0013900118,0.0018524756,0.0029563512,-0.00046699706,-0.00085916467,-0.0046031218,0.00069273263,-0.0020687706,0.005097167,0.0023658075,0.003588189,0.0074547788,
0.0005403801,0.0023997842,0.004340043,0.0043282517,-0.0038253546,0.0026369623,-0.0017957548,0.0038184034,0.00092317211,0.00083328677,0.0046298811,0.0025220888,0.0044214605,0.0011744369,
0.0031569813,-0.001731494,-0.0006171875,0.00073049842,0.00094527686,0.00098291714,0.0012595971,0.0078343146,-0.0022394765,0.0010194005,-0.0024779074,0.0022397188,2.7077385e-05,0.003123018,
-0.00020768146,0.0011074257,0.0012564729,0.00014876085,-0.0017463551,5.5738877e-05,-0.00060317455,-0.0062731077,0.00020386343,-0.0014690738,0.0016128599,-0.0037303696,0.0021047164,-0.0026376682,
0.0024159056,0.00095832439,-0.005595823,-0.00011248556,-0.0010594523,-0.0010653704,0.00060182995,0.0043773787,-0.00079966638,0.00052647183,-0.0032939378,-0.0020831015,-0.0017999217,-0.00051607971,
0.047595562,-0.054277979,-0.019405211,-0.093459195,-0.016515291,-0.011408936,0.020355437,0.028434248,0.0070566639,-0.0052824008,0.004115905,0.012510933,-0.027049273,-0.040464501,
-0.029720122,0.015816164,-0.01952977,-0.049794353,0.0065437677,0.028439812,-0.01020011,-0.021913697,0.0077098354,-0.031427461,-0.021222069,-0.067814888,-0.14502615,0.020081612,
-0.01266528,0.026382121,0.00028668602,-0.0026503627,-0.0080355973,0.0032779563,-0.0032884922,-0.012403929,0.011002727,0.019336781,-0.0070123468,0.0010363361,-0.047703909,-0.0038260639,
-0.035530452,0.048378684,0.017027183,0.0034075188,0.021106525,0.0046049386,-0.0011239724,-0.019297883,0.0038959616,0.018018301,-0.026831577,0.012723956,-0.047039832,-0.012896237,
-0.046193605,-0.0010936911,-0.019580229,-0.014266746,0.0031735816,-0.00065413989,0.0065973223,-0.077484222,0.011883667,-0.037501871,0.0019208131,-0.015476403,-0.042609183,0.034790814,
0.09773315,-0.076327964,-0.049954421,-0.026875946,-0.018074462,0.004895363,0.0067908116,0.17083889,0.010040416,0.018424521,0.013269548,-0.036031548,0.026935314,0.024886122,
-0.028762767,-0.023350897,0.11023725,0.061065993,0.041000037,-0.019198069,-0.024114381,-0.062274263,-0.0091814425,-0.074694854,0.051218548,0.024524561,0.0074732242,-0.0023691016,
0.048141984,0.034643176,0.026258894,-0.013617437,0.0015373238,0.0057737484,0.0010099674,0.03136585,0.0014032416,0.0087641464,-0.023641513,0.0026688097,0.03293341,0.013426089,
-0.018295882,-0.02890525,0.032227219,0.08183441,-0.011992951,0.021219246,0.02070456,-0.020628178,-0.023440162,0.020059888,-0.021610671,-0.031548505,-0.055605341,-0.033133226,
-0.012519622,-0.016418987,-0.020836679,0.080660914,0.025445462,-0.019539864,-0.014291426,0.030169541,-0.017161708,-0.018540727,0.0083348966,-0.051652213,0.062152729,0.033175347,
-0.0084187617,-0.0065599146,0.080180861,-0.058854588,-0.032749599,0.0029346765,0.013929208,0.0025485326,-0.032385241,-0.0033692829,-0.0013550244,0.088114854,-0.053311848,-0.002738759,
0.013556549,0.03680121,0.019460269,0.087307571,0.046083898,-0.018556393,0.028275566,-0.040388738,-0.0082039521,-0.0075374871,-0.049287441,0.039248644,-0.00774152,-0.020800617,
0.022764214,0.018264658,-0.027104669,-0.01140817,-0.002599835,0.020846866,0.0022407491,0.018138,-0.005246833,0.0093663905,-0.026539874,0.011606374,0.020777193,-0.015669517,
0.0049384027,0.025604341,0.016882298,-0.0017914755,-0.048550653,-0.0024347358,0.01743796,0.010573968,0.0012402749,-0.0065809295,-0.022580756,-0.006772456,-0.040913098,-0.020839561,
-0.024547805,0.011951965,0.0640519,0.025855432,-0.024706363,0.010438382,0.013392047,-0.094754121,-0.0018871995,-0.0077577748,-0.0094861734,0.077379224,0.0011831325,-0.052528416,
-0.14934096,-0.28094193,0.060924584,0.62434831,0.11036659,0.022332253,0.28853578,0.18951392,-0.21802453,0.061959835,-0.068128313,-0.22067425,0.091709258,0.024472669,
0.0017092301,0.0014684373,0.0014059796,-0.00350574,0.0049523933,0.0025597889,0.0024802982,-0.0035880911,1.4197093e-05,-0.0065316417,-0.0049837672,0.00095875624,-0.0020788019,-0.0078672667,
1.0088956,0.011785238,0.13168672,0.83096118,-0.071137189,0.06049732,0.19894804,0.25566432,0.1192364,0.099645997,0.10494625,0.069172117,0.62364819,-0.1303823,
0.0045324512,0.0069026297,-0.014411779,-0.0081741927,0.0076680182,-0.0093168002,0.0037557931,0.0078189993,-0.0045544616,0.0048493967,-0.021817188,0.0035585118,2.677425e-05,-0.0064400576,
-0.0023930335,-0.00023682122,0.0030079467,-0.0052431583,0.0010031793,-0.0056633441,-0.00021339724,-0.014024981,-0.0039818727,-0.0041717202,-0.0084572092,0.015901433,-0.013481944,-0.01289336,
-0.00088379727,0.003952048,0.00093166334,-0.0036860915,0.0052837506,0.0034234097,-0.0016379471,0.00018496815,2.5001853e-05,-0.0031916678,0.0017192856,-0.0020798618,-0.0031601975,-0.0026932609,
-0.028888103,0.090026879,0.19245845,-0.13754644,-0.049873539,0.089788813,-0.020639389,-0.049321278,0.12770009,-0.039160626,0.17150333,0.10102856,-0.10078658,0.021885749,
-0.36418296,0.084085589,-0.083453116,0.21023667,-0.21003658,0.02181968,-0.0097829105,-0.24118668,-0.0004621538,0.11776904,0.090201785,-0.09509657,-0.10027102,0.050959371,
-0.58039708,-0.24376789,0.19719531,-0.55907574,1.1883705,-0.2757904,-0.21293745,-0.1159089,0.22875817,-0.62484235,-0.29860916,0.27975057,-0.48753434,0.1991011,
-0.048934468,-0.028717271,0.083046406,-0.032466,0.0080701273,-0.0011840169,0.0022407389,-0.060870704,-0.024006177,0.026936027,0.015684476,-0.02132911,-0.04913792,0.0090196123,
0.21072618,-0.15972011,0.029569265,-0.017799751,-0.059903244,-0.02830909,0.030572986,0.204549,0.033354443,0.019985761,0.061327346,-0.0088354104,0.22000748,-0.11499206,
0.083253906,-0.029375567,0.026144247,-0.041154833,0.038618282,-0.014832083,0.01894564,0.075334482,-0.0046859797,-0.027091174,0.045708488,0.019426326,0.037642258,0.020762934,
-0.08375366,-0.095791679,0.00077286424,-0.016981911,-0.07170449,-0.037460339,-0.021086305,-0.092583556,-0.0036954258,-0.049908627,0.067970619,0.013997723,0.0087758242,0.0018645248,
0.0020758213,0.013057707,0.03889139,0.0076306713,0.040879992,0.018010288,0.010672525,0.052902856,-0.0086422165,0.018439409,0.038831091,0.0033307021,0.018781795,0.051931343,
0.042380934,-0.026837043,-0.032751423,0.022212307,-0.033086505,0.012315523,0.016376325,0.0064731662,-0.0027312961,-0.0094781383,0.026165863,-0.026182218,0.047179149,0.051781952,
0.082833793,-0.042308796,-0.010717744,0.067925945,-0.00533053,-0.0019763964,0.033742965,0.086741868,-0.013620194,-0.023909024,0.0070696252,0.02498203,0.084438383,0.043238281,
-0.050119354,0.053701841,-0.039033475,-0.010664571,0.031646809,-0.019240187,-0.012508931,-0.071001696,-0.011671224,-0.0176059,-0.016245124,-0.01584807,-0.030302785,-0.042724574,
-0.04198572,-0.016029512,0.11448603,0.044537151,0.11037234,0.022895992,0.01640119,0.0091915098,-0.030589276,-0.058452238,-0.016485561,-0.027076611,0.011608589,0.015622344,
0.07799294,0.063008787,-0.044864605,0.031295969,-0.063812084,-0.014333057,0.014731843,0.032152723,-0.011264505,0.1056523,0.011356973,-0.045188152,0.031999837,-0.034400653,
-0.017985693,-0.094589303,-0.0035499697,-0.023752111,0.03671757,-0.10741611,-0.0023819683,-0.094669795,0.0021022592,-0.1613902,0.032512128,0.059395777,0.074150177,0.045517237,
0.025998085,-0.067477223,-0.0022540538,-0.021949952,-0.020039383,0.0052957555,0.0026432559,0.079548284,0.010193749,-0.0088136171,0.034054383,-0.06510812,0.061298124,0.025914374,
0.0860081,-0.061361985,-0.048751854,0.032684658,-0.046771157,0.024812721,0.024114951,0.063096835,0.010837385,-0.0025128988,0.043613558,-0.044348047,0.053486715,0.017960428,
-0.03658172,-0.054957445,0.069131582,-0.046447152,0.062591922,-0.01322089,0.00011094428,0.0069272893,0.02420119,-0.01623569,0.034762938,0.027303241,0.0077399807,-0.0049011304,
-0.0041328949,0.0024179265,0.0016479388,0.00137096,0.0021201226,-0.0021925784,0.0015521464,-0.0017085288,0.0004560288,0.0017970328,0.0024941809,0.00092497821,-0.0047979934,0.0024002409,
0.0022530281,0.0072711083,-0.0053352389,0.0054484947,0.0045472979,-0.0029163206,0.0023858303,0.00030195794,-0.0026140695,0.0016877436,-0.00021396817,0.0010112588,0.0082868368,-0.0019717111,
0.0002797711,-0.00017579341,-0.0013166953,-0.00070898045,0.00054699423,0.0011085699,-0.00054951826,-0.0019498533,0.0010668114,-0.00037005353,-0.0026631946,0.0028102044,0.0034081415,-0.0024877799,
-0.0040370569,0.0024935502,0.0020506468,0.0016981232,0.00067909666,-0.0010561801,-0.0021583805,-0.0052672528,-0.00011233637,-0.0033429151,2.3226487e-05,0.0021236911,0.0026485286,0.0022727553,
0.00063643824,-0.0020453487,-0.0012363751,0.0018865894,-0.0022768423,0.001071293,-0.00052561675,-0.00037963863,0.00064010653,0.0025061433,0.00017316978,-0.002057152,0.0043745393,0.0017555408,
-0.0019398,0.0036105701,0.0014597438,0.004042088,-0.0021767637,0.00048171464,0.00017093734,-0.0029080782,0.0021918216,0.00010282676,-0.00098766878,-0.0028223868,0.0035429135,-0.0016887384,
0.0060803628,-0.0054017502,0.00032432545,-0.0056013625,0.00035527308,0.00076805198,0.0014717909,0.0059693755,0.00057284053,-0.0019543781,0.00044180881,0.0025000301,-0.0015641385,0.0042067982,
0.00069405383,0.0014326586,0.00012012807,-0.00054766207,0.001392536,0.0024117393,-0.001361031,-0.0010429828,0.00028202932,-0.0040646317,-0.0012035253,0.0032247445,0.005414995,-0.0015299675,
0.0020248702,0.0018128834,-0.0025957263,-0.0064987905,-0.0043107808,0.0017620969,0.00088485717,0.0016916097,0.00043996671,-0.0022680477,0.00022620419,0.002297015,0.0041311702,0.0018202603,
0.0024807256,-0.0061441125,-0.0037715171,0.0023908426,-0.0058930069,-0.00046721926,0.0012098243,0.0044146688,-0.00021003553,0.0061399894,-0.0027692646,-0.003638799,-0.002859261,-0.0068230443,
0.00039226546,0.0040596538,-0.0070611247,-0.00076628173,-0.0019311579,0.0026193793,-0.00070167082,0.0066307146,-0.00066319068,0.0003790807,-0.0082779799,-0.0049417698,-0.0026762868,-0.00035640316,
-0.0041601257,0.0036104159,-0.0044517101,0.0040167812,8.2790505e-05,0.0017788482,-0.0020812444,-0.0023263663,0.001085696,-0.00042550873,-0.0014579283,-0.0030121684,0.006946792,-0.00087734784,
0.00061355154,-0.00028134144,-0.0047167911,-0.0021949794,-0.00042144835,0.0012377303,-0.00033434779,0.0032569442,0.00017240677,0.0019615122,-0.0031814935,-0.00012601874,-0.0017346285,0.0027779898,
0.00083642603,-0.00040226305,0.0031986094,-0.0018348579,-0.00034986921,-0.0001496591,0.00018986086,0.00035889085,0.00077321642,-0.0015305168,0.00045858492,0.0013170679,0.00014124487,0.00089918909,
-0.067861275,-0.012320986,0.052079864,0.15030491,-0.0034472134,0.0031173665,-0.037319204,-0.046178674,0.0042659668,0.020431987,-0.017142577,-0.0018281987,0.052175783,0.082239927,
0.036258461,-0.012966773,0.050501331,0.13158354,-0.085247283,-0.016828749,0.013718428,0.035114934,-0.011474802,0.035363663,0.043693374,0.03615201,0.15625216,-0.018205838,
0.005600411,-0.030246215,-0.015085846,-0.007809182,-0.028263452,-0.0041986581,0.021785405,0.047211288,-0.0064558141,0.0040993347,0.003453083,-0.036369098,-0.045197145,-0.009057909,
0.022657736,-0.053481893,-0.018399334,-0.028864516,0.002079414,0.004510296,0.0070095158,-0.0019493838,-0.0062132073,-0.012202787,0.010898358,-0.021994794,-0.010638534,-0.035606365,
0.065021941,-0.029172895,-0.041165271,0.00062674428,-0.025379553,-0.012679043,0.0049050115,0.063930571,-0.0041930583,0.014698988,0.0073757707,0.024878326,0.024418331,-0.06094739,
-0.035141113,0.043729416,0.030880352,0.061522244,0.041817278,0.00080563526,-0.011423954,-0.053709116,0.0083306099,0.0013915056,-0.01617628,0.051751557,0.076178826,-0.024812932,
0.12551874,-0.0059727529,-0.13550935,-0.1381882,-0.078584295,0.00708952,0.01369849,0.10215854,-0.019273438,0.066393501,-0.041076122,-0.061351596,-0.014252659,-0.013709647,
0.0015494378,-0.039227364,-0.028355759,0.009348289,0.0074822168,-0.00070649874,0.015390724,0.023753463,-0.010893586,-0.00061177577,0.014184678,-0.01589344,-0.057467485,-0.018627595,
0.055020207,-0.016452368,-0.028852239,-0.013439783,0.063351145,-0.0094876823,-0.046769897,-0.038602397,0.021376556,-0.046508932,-0.0044284179,0.10586671,0.097393509,0.095456066,
-0.0023645498,0.011484364,-0.00074193561,-0.090000172,-0.036125206,-0.019509355,-0.0064882079,-0.033611539,0.0074085302,0.011608886,0.011983311,0.04339814,-0.13809745,-0.0065486141,
-0.049877509,-0.073734823,-0.09509341,-0.21159747,-0.014127398,0.016762087,-0.016950876,0.00035739286,-0.016036741,-0.037079231,0.063459801,-0.054371126,-0.14510913,0.08416956,
0.046422788,-0.025066485,0.028947893,0.018855986,-0.041334343,-0.030858195,0.016842501,0.03210634,-0.0080238249,0.024873527,0.02954866,-0.010419688,0.0039576562,-0.019498911,
-0.0072309947,-0.013091926,0.034471183,0.028754059,0.0098448215,-0.0088747048,-0.0087160416,-0.045537983,0.010052328,-0.013524025,0.03822524,-0.0029346896,0.039939404,-0.00060465589,
-0.019234183,-0.0098917244,-0.018372622,-0.085567038,0.067216152,-0.031993484,-0.010598761,-0.040164611,-0.010527292,-0.034306489,0.020152033,-0.0045912409,-0.08776041,0.032938622,
0.058187096,0.029678577,0.0065265873,-0.031738162,0.049285747,0.016082866,-0.011621676,0.0080591162,0.018410349,0.033243808,-0.020359643,0.0054733323,-0.021866941,-0.0042789087,
-0.035039337,0.10754645,-0.081327654,-0.40962375,0.096465879,-0.028165265,-0.068276612,0.049799954,0.067372273,-0.17113184,0.04689862,-0.19259417,0.09455837,0.12036933,
-0.00045057606,-0.0021071315,-0.0049038038,-0.0023519672,-0.0020478611,-0.0026470619,0.00056561358,0.005043607,0.00080688453,0.0039377342,0.0029827619,-0.0072852317,0.0027239279,0.00075939428,
-0.57901428,-0.23669982,0.19305715,-0.53744694,1.1752323,-0.27170714,-0.21023779,-0.12131906,0.22104877,-0.61196341,-0.29562784,0.2744464,-0.46907975,0.20334785,
-9.9082372e-05,-0.0071358021,-0.0080914162,-0.004051909,-0.0016361194,0.0021484428,0.0011764716,0.0083314137,0.0036700801,0.0018447,0.005171955,-0.0087234169,0.0043200734,0.0034413247,
0.0018074933,0.004807168,-0.0066523563,0.005226759,-0.0014769388,0.0017529522,0.0026848696,0.0029055808,-0.0012705413,0.0062867151,-0.0037058691,-0.0041528276,0.0025896568,-0.0039813253,
0.00070168254,0.00071528234,-0.0033731837,-0.0032101176,0.0015467972,0.00064276104,-0.00046887247,3.1275425e-05,-0.00028342779,-0.0022094391,-0.00085460881,-0.0012148395,0.00023763801,-0.0011358006,
-0.036917663,-0.0037100005,-0.27577377,-0.13778808,0.026977018,-0.20704131,0.083655791,-0.11839515,-0.094101279,0.083903259,-0.052805934,-0.094158617,-0.15721366,-0.073246132,
0.12700196,-0.0019147573,-0.043845672,0.1646853,-0.018095269,-0.025748933,-0.012280834,0.068066039,0.085963795,0.092962324,-0.059617019,-0.043914093,0.29026052,0.17189492,
-0.74554056,0.077104278,0.51080284,0.16897924,-0.39707246,0.65759192,-0.76820707,-0.011730232,-0.081325654,0.19565923,-0.14280397,0.29440634,-0.63855759,-0.1233339,
0.006946631,-0.023498799,-0.018591168,-0.033638242,0.0072658998,0.034020535,0.018821707,0.072802839,0.0075894337,0.010596728,-0.011779904,-0.083481938,0.011422363,-0.013329492,
0.035045268,-0.068933276,-0.084229136,0.15067507,-0.034312337,-0.076191294,0.034583833,0.17370331,-0.054772892,0.0098624191,-0.004985168,-0.11582807,0.11787486,-0.075025015,
-0.0015373828,0.073455351,-0.036934762,0.032937191,-0.0071386183,-0.060354248,0.00838273,-0.0035359992,-0.010235509,0.014904953,-0.021652203,-0.043704959,-0.039600559,0.0098196545,
-0.049110551,-0.056406034,-0.061785909,-0.013718317,0.015677484,0.039299387,-0.041141845,0.037328578,-0.012892735,0.013152895,0.013994027,-0.025933613,0.0066460332,0.0039450088,
-0.030523138,0.020167876,-0.0034894713,0.012808711,-0.0059392344,-0.016451419,0.051785228,-0.045307525,-0.015015808,-0.013969017,0.0082652172,0.021473886,0.027302245,-0.0010673829,
0.01660009,0.027904935,0.017075466,0.028296576,-0.019353155,0.02762154,0.0028184992,0.025255841,-0.0016052589,-0.0047994098,-0.025193629,0.035622066,0.032121949,0.0017328961,
-0.03785677,0.01624711,-0.083029395,0.013466635,0.022837532,-0.030423612,-0.015962435,0.0083070475,-0.029924271,0.022351777,-0.046638495,0.018791691,-0.084964466,0.010009374,
-0.021974624,0.024851962,-0.0067915443,0.028532605,0.0068311444,0.011511528,-0.0022935036,-0.040291939,0.012658549,-0.020173215,0.0026942399,-0.013068135,0.028076627,-0.026846864,
-0.065727117,-0.012632646,-0.076976382,-0.13592772,0.085716407,0.004630582,-0.0045956098,-0.01525719,-0.046462848,0.0069430982,-0.016411583,-0.0011323299,-0.044083093,0.064873261,
-0.014298181,0.038909426,-0.086024492,0.038703126,0.02613759,-0.009485087,0.022153896,0.0011775811,0.0099709615,0.011065188,-0.013408586,-0.048040274,0.062445279,0.0077183605,
0.020141825,0.084311071,-0.16036473,0.040589107,0.0028229996,0.026071794,0.0056047065,0.18491212,-0.031110164,0.097819553,-0.091831575,-0.066077949,0.04581534,-0.048830327,
-0.022746195,0.0096613721,-0.055991226,0.0095216431,-0.013955199,0.046757079,-0.0064834141,0.01136794,0.00044813153,0.027473987,0.01044991,-0.071685146,-0.00035955324,0.010988174,
0.031392649,-0.012969792,0.016994168,-0.0093044773,0.012343488,-0.031790315,0.0090932238,0.019117659,0.0077987464,-0.054743187,-0.017091499,0.034870275,0.010266211,0.0085222964,
-0.025284891,0.036811956,-0.0024114321,-0.029973979,-0.046071842,0.0090455716,-0.038180344,0.0043292697,-0.0043014141,0.01003528,0.0066966304,-0.043094255,-0.034590124,0.0262996,
-0.0024055399,0.0010464337,0.0026198174,0.0022562052,0.0020387633,-0.00049767655,-0.0007788277,-0.0010767841,0.00044457638,-0.000610515,0.0016735569,-0.00052705015,0.0029158594,0.0029401003,
0.00044956225,0.00033124929,0.0041278762,-0.0049467353,-0.0010293826,0.0011528467,0.0003833941,-0.0045207414,4.4848826e-05,-0.00027284057,-0.00040252683,0.0032566518,-0.0034973047,-0.0019263103,
0.00031998425,0.00027569937,2.2808974e-05,-0.0035512583,0.0011026428,0.0022974956,0.00083400044,-0.0024485265,-0.00030621147,0.00066840598,0.00035589247,0.00040219617,0.00012777651,0.0001255977,
-0.00049256777,-0.0011992374,0.0036540402,0.0022690457,0.0042369683,-0.0020361549,2.8766057e-05,-0.0026635826,-0.0001521068,-0.0031962711,0.0019707116,0.0059040816,0.0030424074,0.0011647334,
-0.0012017244,-0.00087891336,0.00089544655,0.0010338258,-0.00085297704,0.000272333,0.00075742415,-0.0022834385,0.00019099042,-6.4648083e-05,-0.0001369679,0.00068446126,0.0020600587,-0.00013663427,
-0.0012265849,-0.0017093505,0.0032381268,-0.0029925034,-0.00061958009,-0.0013735419,0.00038171245,-0.0015707841,9.7709781e-05,-0.0012038398,0.0012561703,-0.002821109,-0.00049773047,0.001037049,
7.0608278e-05,-0.00064058166,-0.001986368,0.0045382103,-0.0029574607,-0.00047684192,-0.00077302114,0.0019277293,-0.001119099,0.0011446904,0.00046539408,-0.00017653544,0.0039970764,-0.00043840087,
0.0015113704,-0.00039904493,0.00028890182,-0.0047459687,0.0021059579,0.0003651624,0.0003187664,0.00087835832,-0.00090596886,-0.00077645285,-0.0013363677,0.0026141958,-0.0042913477,0.0011103892,
-0.00012123664,0.00082935601,0.0065492625,0.0033363667,0.0049994466,-0.000673968,-0.00018462707,-0.0036933229,-0.00046560113,-0.00017029378,0.0015412413,-4.3383112e-05,0.0046964077,0.00071120818,
0.0012379463,0.00059175436,0.0017648106,0.0040779059,-0.0026259766,0.00060555271,0.00017575876,0.0054816639,0.0012028474,0.003885784,-0.0019798497,-0.0024323306,-0.00064514374,0.0001341982,
-0.0020328169,-0.0018785704,-0.00074473096,-0.0066469859,0.0028967684,-0.0021620584,0.00035852405,-0.0018386813,-0.0020394634,-0.0018317875,-0.0015039576,0.0019091018,-0.0071616865,-0.0043835012,
-0.0023474729,-0.0032579287,0.00071955223,-0.0067249083,0.0029004435,0.00042574397,-0.0010047278,-0.0030341789,1.8053996e-05,-0.0039131466,0.0026710167,0.0026067947,-0.0006605756,0.0020201721,
-0.00062495762,0.002219394,0.001015641,0.00060273779,0.00045091809,-0.0013212625,-0.00068838309,0.0008164692,-0.001166458,0.0013603814,-0.001982994,1.8993453e-05,-0.00058649886,9.7177284e-05,
-0.0013161605,-0.0010524293,-0.0018374794,0.0023606471,0.00097986497,0.0008001243,4.4890298e-05,-0.00077102666,-0.00011072735,-0.0015535791,0.00067714643,-0.0015656612,0.0011682619,-0.00066985277,
-0.0037168902,0.0012379484,0.014951509,0.043756657,0.018248109,-0.021261228,0.015144276,-0.074261883,0.0095286027,0.010452085,0.032188573,0.016460957,0.021027466,-0.058424643,
0.02331758,-0.039766469,-0.032470102,0.055857277,-0.0046947758,-0.030188862,0.029488644,0.058186342,-0.027619873,0.012686013,0.013960964,0.029144118,0.020299491,0.014252523,
0.0043674002,0.0067782293,-0.029403787,0.027050191,-0.0073427034,-0.0055898543,0.0065029974,-0.0062531913,-0.011460496,-0.0057838411,-0.021168377,-0.008180137,-0.0013183481,0.018131133,
0.019929622,0.0045301362,-0.022208606,-0.0045023346,0.0051232399,-0.0040838615,-0.0030572574,0.042391926,0.008533025,-0.00057922233,0.0065340649,-0.023072164,0.015434662,0.019400989,
-0.0017758569,0.0034320513,0.013235843,0.010414581,-0.0013804212,0.0033587262,-0.0083635094,0.046994382,-0.012264564,0.023984932,-0.0089611706,0.0033106819,-0.017394904,0.017964392,
0.034699638,-0.040047501,-0.011156839,0.04299353,0.030927738,0.0073256505,0.017887107,0.018734002,-0.0012871031,0.001197443,0.019204947,-0.024288844,0.027622545,-0.060311813,
0.079478974,0.037271342,0.015940661,-0.016536917,0.0086380023,0.017058642,0.035297549,0.057067246,0.01595725,0.030066012,-0.056558994,0.021124312,0.039694263,-0.045546151,
-0.027473677,0.013146938,0.011307611,-0.10816529,-0.0038338137,0.01495999,-0.0016132551,-0.0029147963,-0.0019428152,0.0069463043,0.017592865,-0.0088216664,-0.1115556,0.017038285,
0.075235779,0.011866731,-0.069261145,0.048570555,-0.051692461,-0.01348427,0.018061026,0.085855644,0.026599231,0.063255789,-0.039635918,-0.0029447343,-0.017200377,0.048857521,
-0.022452157,0.041263916,0.076993856,-0.018516224,0.037844767,0.029469725,-0.023106365,-0.014682314,0.0092146436,-0.027745381,-0.014977825,0.088323791,0.044281014,0.036212911,
0.0081496836,-0.0023111145,0.05067951,-0.049052781,0.015996414,0.038322525,-0.030129012,0.036404586,0.0012902433,0.018567707,-0.032658435,0.035248771,-0.016982652,0.022618548,
-0.025264994,0.0068770635,0.007701957,0.015069781,0.0010517671,-0.0055279802,0.025014428,-0.0078149825,-0.0025755288,0.0214377,-0.0089988133,-0.01438412,-0.0023987452,-0.029287319,
0.0097233142,0.026966446,-0.02947271,-0.00057934949,-0.0040708693,-0.0011159628,0.0018171115,0.020148583,0.0011605718,0.0097689838,0.0099482568,-0.041255264,0.023145531,0.0064048136,
0.0099163522,-0.0018435607,-0.013418913,-0.011711255,0.0037428959,0.0093829938,-0.0059466948,-0.030427476,-0.021393362,0.018561697,0.00085579184,-0.0037044639,0.0058531986,-0.028255658,
0.0130958,-0.0078079502,-0.05827475,0.03923108,0.0037641949,-0.032921011,0.029837081,0.0038917523,0.0038810646,-0.0058465099,-0.0076470237,-0.022424695,-0.021262557,0.020949667,
0.17651179,0.27453728,-0.010142238,0.4464068,-0.19103301,-0.043157046,0.042337646,0.40410626,0.023290754,0.16983234,-0.15315716,0.032045942,0.82774156,-0.33673063,
0.0012192601,0.00030138914,0.00043682951,-0.0010313499,-0.0054029149,-0.0017692449,0.00010514744,0.003026424,-0.0035761135,0.0039415226,-0.0023769726,-0.0027352021,-0.0031828021,-0.0036965193,
-0.72950245,0.076976128,0.53180074,0.17488112,-0.39245004,0.66828289,-0.74751639,-0.00032405656,-0.076285552,0.19161208,-0.14421674,0.3055178,-0.61091576,-0.14412641,
0.0029188189,0.003630734,-0.012078577,-0.0096412984,-0.0019408421,0.0011575456,-0.0011713722,0.0040738261,-0.003453664,0.0039087515,7.3326424e-06,-0.0051024688,-0.00390182,-0.007182202,
-0.00076872392,-0.0023309287,0.010168551,-0.0089094623,-0.0067446407,0.0053679527,0.0024360226,0.0011959831,0.0049310069,-9.6273151e-05,3.3294513e-05,0.00582406,-0.0069060255,-0.0030480242,
0.0024536669,0.0019620853,-0.0020748031,-0.00010427086,0.0010830819,-0.0057366323,0.00071071592,0.00048140693,-0.00055067809,0.00091807493,-0.0010416872,-7.6006642e-06,0.0071915448,-0.0071811614,
0.35282449,-0.12525791,-0.34638501,0.028717503,-0.24224952,-0.15248448,0.15326801,0.39847465,-0.092606981,0.22492184,-0.24314823,-0.26677515,-0.25279255,-0.20358507,
0.0048100472,-0.066206996,0.10135354,0.31404834,0.085041892,-0.058457123,0.067700921,0.15342172,-0.018676847,0.037028335,-0.10267553,0.13484441,0.017212621,0.10161795,
0.0094869412,0.31681727,0.66582578,0.34193661,-0.021774726,-0.030404601,0.088216337,-0.33049648,0.12795813,-0.079688545,0.12825004,0.76451955,0.32851108,0.11037303,
-0.039694387,-0.086261203,-0.030750327,0.017387756,-0.070377395,-0.024005042,-0.017099094,0.030868783,0.0063004794,0.004509464,0.013319848,-0.028846631,0.14063292,-0.025022406,
0.077043344,0.019323525,0.03646551,0.064483278,0.033667386,-0.0032640795,0.040555223,0.031848342,0.011403348,0.022815746,-0.017762668,0.020659204,0.079677359,0.092440183,
0.047599037,-0.024284071,-0.10560433,-0.047389054,-0.071411985,0.025501627,-0.016968876,0.11518679,-0.0018679886,0.06951849,-0.030073821,-0.19787215,0.041664681,-0.068815209,
-0.052577514,0.04073612,0.069162918,-0.023060717,0.088008842,0.0080307148,-0.019899717,-0.074224378,0.0082610077,-0.073998254,0.019939454,0.068022683,-0.00013223988,0.053354928,
0.03260195,-0.010998875,-0.059026554,-0.045352689,-0.0071554986,-0.018795514,0.00039902093,0.072120171,0.010031475,0.043410864,-0.017207153,-0.052642952,-0.084873922,-0.012979176,
0.025494226,0.0068195556,0.01249049,-0.00044769122,0.0071891921,-0.028236695,0.016992083,0.00022017973,-0.0067070996,0.014626108,-0.0098260324,0.0016119706,-0.024148058,-0.043178021,
-0.048253693,0.0014559398,-0.028004751,-0.066225914,-0.017466188,-0.0060668055,-0.016908044,-0.047634096,0.0093403565,-0.003699768,0.033541184,-0.033543501,-0.065907418,-0.022257052,
0.028777349,-0.014334862,0.06425293,0.016846724,0.0027930234,0.00600929,0.0098586082,-0.014730223,-0.0037045447,-0.0086931947,-0.0064017395,0.050236866,-0.010423922,0.025099587,
0.023001944,-0.052335568,-0.14730388,-0.044337466,-0.0083491999,-0.032394899,-0.0039861362,0.10157135,0.011310525,0.010353827,0.013203901,0.026023829,0.057278504,0.00077435864,
0.08394044,0.00022397294,-0.038916259,-0.049071071,-0.061284973,0.020868397,0.020632828,0.043356551,0.0016065796,0.087916301,0.045906624,-0.052155174,0.073154005,-0.011744477,
0.040190136,0.0118554,0.0078509492,-0.050548125,-0.11054096,0.016092272,0.020332254,-0.00015943945,0.027423535,0.010012588,-0.016175668,0.032540781,-0.005643754,0.002576578,
0.043029539,0.031021013,0.13995571,-0.046718396,0.081906526,0.036816773,-0.0050383522,-0.02628085,0.049013003,-0.043207015,0.034036095,0.062077958,0.016747548,-0.018710292,
0.061541714,-0.047730185,-0.16593755,-0.022902663,0.0071799311,-0.031436272,0.011012162,0.06034638,-0.027069994,0.051943876,-0.010280933,-0.04559644,0.0054188998,-0.050452231,
-0.030628594,0.031204821,0.09036338,-0.019665727,0.10197767,-0.019154612,-0.021973983,-0.037964922,0.026093037,-0.064425611,0.053578429,0.015097938,-0.0061706723,0.045301501,
0.003275808,-0.002079189,-0.003675184,0.0020426484,-0.0014407222,0.0007356575,0.0012178986,0.0033382192,-0.00045889832,-0.00015571112,0.00073262231,-0.0028632942,0.00043628692,0.0035725735,
-0.00051535515,-0.0033145545,-0.0075641568,-0.00054551898,0.0044768949,0.001676106,-8.9815544e-05,-0.0021663579,-0.0026365101,-0.0044859162,0.00045293692,-0.0035274234,-0.0011722659,0.0041246605,
0.00033618222,-0.00077301235,4.6789261e-05,0.00070923144,-0.0023934508,-0.0028778468,0.00017000735,0.0022844014,-0.0013515204,0.0004672091,0.0012669375,-0.0021483458,0.00046903972,-0.0023643681,
0.00054559097,-0.00045307319,0.0021964828,-0.0015727478,-0.0041699768,-0.001072351,0.00022522995,0.00036599775,-0.00058114201,0.0013696276,-0.00081742404,0.0025690102,-0.0054206307,-0.00026467191,
-2.4140315e-05,-0.00024057121,-0.0031022831,0.0011928061,-0.0014827038,0.00030435599,0.00049484678,0.0014586376,-0.00086818011,0.0016753389,-0.0012412191,-0.0014214345,0.00018402547,-0.0003841737,
0.0002295075,0.0010048544,7.6286361e-05,0.002253871,0.0017147345,0.0016922463,0.0014893179,-0.0014140553,-0.00059976712,-0.0032965069,-0.00081710267,-0.0043217557,0.0030043151,-6.9365278e-05,
-0.001544708,0.00131415,0.002640852,0.00073632663,0.0029812159,0.00011892317,-0.001850243,-0.0025075648,0.0007290514,-0.00078723098,0.001982423,0.0004099516,0.003105468,0.0055747522,
-0.00052759897,0.00019950777,0.00023401256,-0.0012639171,-0.0017272412,-0.0038026312,0.00059249124,-0.002104698,0.00063104821,-0.0022002966,0.00056644959,-0.00021771198,-0.004294229,-0.00047095335,
0.00088669506,0.0050176966,0.001456346,0.0048632269,0.0058139112,-0.002806992,0.0018371999,-0.0037280083,-0.0017362724,-0.00051272433,-0.0038314251,0.00062635953,-0.0070910822,-0.0042628007,
-0.0011874175,-0.0023018003,-0.0010339636,-0.00059523692,-0.0023278854,0.0026204078,-0.0026066813,0.0039831629,-0.0011408742,0.00022078634,0.00081465129,-0.00082242059,-0.0039953999,-0.00067598024,
0.00072054615,0.0034914492,0.0036769647,-0.00019812913,-0.0026505985,0.0015723018,-0.0042999728,0.0014754692,0.00046800551,-0.0010318148,5.623595e-05,0.0037430408,-0.00080648126,0.00065133856,
-0.0006522645,0.001193983,0.0066788313,-0.0032340265,-0.0011795426,-0.0012578461,0.00058840451,0.00040260962,-0.00020515985,0.00036799155,0.00067024754,0.0035648106,-8.9086257e-05,0.0014884045,
-0.00081012208,0.0011468163,-0.0015945876,0.0016947288,0.0013677468,-4.6923417e-05,-0.0010337042,0.00045593348,0.0013088995,-0.00081308598,-0.00034699167,0.0015972631,0.0015640427,0.0021199311,
0.001132542,0.0018351438,0.0011096009,0.0003185066,-0.0025777483,-0.00034987846,0.00020343005,-0.00056864079,0.0018194704,-0.0012052936,6.3570267e-05,0.00069647648,-0.00040342753,0.00027988182,
-0.011652421,0.0059257828,0.0039684948,0.090931089,-0.0034267635,0.011378068,0.0016047306,-0.023992002,0.004718392,0.051897111,0.00017805264,-0.010460467,0.037049983,0.0063805809,
-0.0041330497,-0.014093199,0.02118667,0.041145584,0.026607788,-0.0010543857,-0.020088594,0.0072195609,0.0039933685,-0.041505488,0.013135474,0.021255978,0.11321134,0.041738352,
-0.037117314,0.011809012,-0.0095857428,-0.079093416,-0.0009184735,0.010916222,-0.020430247,0.00016213552,0.0026901445,0.0055398468,0.0046955777,-0.034536523,-0.063247427,0.010845906,
0.01487122,-0.010616411,-0.036799628,-0.002650521,0.00067835619,-0.0070301699,-0.00013746975,-0.023491807,0.001383276,-0.012200273,0.015777507,-0.0019450393,-0.00084959641,-0.025916446,
0.02741763,-0.015538473,-0.030176173,0.01341746,0.029304702,-8.9146868e-05,0.0039428175,0.034836492,0.0014706974,-0.017348497,-0.0076009803,-0.0095428269,0.017035829,-0.032054348,
-0.00046923792,-0.0022083738,0.036861386,-0.020293698,0.036685395,0.045510243,-0.019704945,0.021623874,0.005639473,-0.022959405,-0.031497201,0.0373391,0.03223473,0.068593655,
-0.011024031,-0.0025272363,-0.030683009,0.039088762,-0.027581575,0.018922075,0.0044238897,0.009418563,0.028616096,-0.026278593,-0.020741719,0.0089111244,0.066090299,-0.049404781,
-0.021433052,-0.0051958785,-0.0065351581,0.003334877,0.0099717157,-0.0019139795,0.0013376754,-0.01407511,0.00037313348,-0.028755283,0.014878603,-0.0098243885,0.018319047,-0.0093251708,
0.096846636,-0.038204684,-0.14967732,0.050214812,-0.068508011,-0.011891929,-0.016795154,0.098114805,0.0082488386,0.028172099,0.0053419457,-0.079512115,0.076345497,-0.079903397,
0.0047725349,-0.039686049,-0.0095110445,-0.011418792,-0.026905908,-0.015516537,0.01419054,0.047990624,0.02478065,-0.034585721,0.0040987959,0.019438858,-0.075073169,-0.024877309,
0.014213685,-0.025461988,-0.040851389,0.013716939,-0.038765556,-0.0072436616,-0.001599438,0.019649393,-0.012215541,-0.0049849829,-0.01961767,-0.031323421,0.0514001,-0.051792554,
-0.011970151,-0.012904919,-0.0058474037,0.036291975,-0.026569723,0.010318313,1.9324914e-05,0.012487763,-0.0064798768,0.0017856581,-0.0053872735,-0.065031638,0.070029835,-0.019882522,
0.0051081137,-0.0074030509,0.011209922,0.035508297,0.0076704196,0.014404724,0.0016956747,0.011356156,-0.0011458646,0.015635528,-0.0079958972,-0.030395178,0.017428908,0.033790796,
-0.030468044,0.034103057,0.022222901,-0.009484106,0.010343695,0.0063963277,0.013315001,-0.049348998,-0.0010368072,-0.0088564621,-0.0070437939,0.032025251,-0.042842153,-0.048148715,
-0.019488671,0.0015760954,-0.020452557,-0.020458054,0.055641143,-0.0016367241,0.0010763137,-0.025537008,-0.018042747,0.043713083,0.025641053,-0.069034074,-0.046362547,0.011858687,
0.004024719,0.12702301,0.10087598,-0.28912487,-0.10206633,0.10237613,-0.11486561,0.046705969,-0.085787985,0.34861551,-0.091897629,0.14293009,-0.068540991,0.099282244,
0.00083367379,0.001887855,0.0063887329,-0.0015445127,-0.0040792901,0.0067866142,-0.0011716565,-0.0037143439,0.00062779198,0.0067451762,0.00085573957,-0.0020949576,0.0032142141,0.00039284093,
0.022750568,0.30467532,0.66048585,0.35744991,-0.023328203,-0.03225222,0.094837114,-0.31457534,0.12929729,-0.076689351,0.11815792,0.78108859,0.34738036,0.11082928,
0.0033098354,-0.012233833,0.01218539,-0.014068884,0.0066841957,-0.0069066168,0.0027336193,0.011479225,-0.0036792508,-0.00015514145,0.0047258325,0.0083437489,-0.0080869908,-0.0022163929,
-0.0052434659,-0.0042133066,-0.014366212,0.011401351,-0.01026874,-0.00049780536,0.0027413596,0.001453889,-0.0030883019,-0.00017620608,-0.0096930296,-0.011847397,-0.0071983201,-0.0072454075,
0.0045058187,0.00019250648,-0.00035443021,0.0021449058,0.00244349,-0.0013760568,0.003830624,0.00078229608,0.0016563935,0.00043152092,-0.0027528897,-0.0071061541,-0.0040679411,-0.0032056772,
0.19756473,-0.095807115,-0.10804318,0.30975506,-0.078245124,-0.039525805,0.090965161,0.22945925,-0.079799031,0.14634914,-0.11988654,-0.15949659,0.075895578,-0.16441576,
-0.10380537,-0.028911566,0.056815334,-0.081498157,0.089253769,0.0015280913,-0.019442557,-0.31491166,0.0090133939,-0.006404234,6.696181e-05,-0.039127076,-0.13740209,-0.17979852,
-0.16366149,-0.11195715,-0.45382412,0.012288834,0.048682518,-0.025920514,0.0093413926,0.16801087,0.048013869,0.056247706,0.3716238,-0.42569566,-0.30151597,0.319168,
-0.042734479,0.034151745,0.013197704,-0.067973185,0.04011637,-0.0030148225,-0.0024572343,-0.059615675,-0.0058101477,0.0037653765,0.0037568515,-0.026285699,-0.090446879,0.015809646,
0.094252645,-0.13347392,-0.073907099,-0.0030882043,-0.058255553,-0.064203903,-0.019702812,0.077778949,-0.025618006,0.019030318,-0.006258261,-0.11556203,0.03962152,-0.12670001,
0.05572005,-0.051832801,-0.0025804655,-0.016368391,-0.075762357,0.01765731,-0.0048584584,0.07930483,-0.0018735514,0.050289206,-0.017000466,0.0039746833,0.025540442,-0.00015975312,
-0.028311918,0.0062873086,0.049728455,-0.0034554016,-0.010816245,0.0033676136,0.0071355406,-0.016023248,0.0030109211,-0.046792838,0.027780871,-0.01112658,0.013103454,-0.0090856372,
0.015359704,-0.042209294,0.012524223,-0.0061514004,-0.055196632,0.014876883,-0.0081399287,0.026416552,-0.0093399983,0.060824199,-0.011628836,0.0076923644,-0.053666496,-0.010254412,
0.014220956,0.00057123877,-0.026157417,0.015895801,0.005748586,0.0073145423,-0.0053804196,0.03662889,0.0064094599,0.0025657717,0.014191072,-0.0064116342,-0.013989994,0.039085748,
0.005778265,-0.026119805,-0.078480879,0.036210583,-0.028736843,0.0039686665,0.0024706567,0.027668748,-0.018651816,0.0094073358,-0.022943608,-0.0032037089,0.034008214,-0.0086704346,
-0.0021380937,0.019619518,0.016265859,0.023617849,0.024227856,-0.00074864363,0.0029807637,0.025345833,-0.0024989459,-0.00067090841,-0.0037050076,-0.00047512851,0.0077683767,-0.025609348,
-0.024532779,-0.0050551662,0.037825719,-0.13645051,0.024085128,-0.016693096,-0.0050346923,-0.08448053,0.0058427774,-0.031902281,0.019629011,-0.029815047,-0.18595298,0.011420994,
0.027322369,-0.020561358,-0.021305385,0.021712994,0.00012909053,-0.0087148752,0.00022035391,0.0064242408,0.0050121064,0.024069506,-0.027650167,-0.018142392,0.050209444,0.014984249,
0.061915637,-0.054510087,-0.019545904,-0.05135422,0.028937004,0.01653538,-0.007309313,0.0005739756,0.026438096,-0.0084812686,0.066957587,-0.050994189,0.10154419,-0.0091807178,
-0.019297002,-0.0093848804,-0.01972914,-0.051423723,-0.052340412,0.040117992,-0.016816647,0.0038968436,-0.0050876579,-0.004674181,0.0053660306,-0.031838734,-0.015874814,0.056302521,
0.037018939,-0.019248723,0.0073282115,0.088463287,-0.01422213,-0.015044337,0.013882484,0.038072491,0.0015751655,0.0013964567,-0.00010079058,-0.03031007,0.066867376,-0.00138151,
-0.010903094,-0.025868514,-0.0068963727,-0.061663247,0.0014727706,0.028478053,0.008985993,-0.014970439,-0.015345719,-0.017861284,0.028684457,0.0089894891,-0.016056518,0.036234424,
-0.0010359402,0.0012562269,0.00023388696,-0.0012967267,0.0028571463,-0.0010704023,0.00047617009,0.0020585294,-0.0010157791,0.0022548692,-0.00028750982,0.0016628033,-0.0021204199,0.00033729518,
0.0010760601,-0.00069936221,0.0048742962,0.00049656904,-0.00050322305,0.0012141119,0.0020549301,0.00024264588,0.0019621527,0.0012067542,-0.0018493803,-0.0012719178,0.0062797214,-0.0023382835,
0.00028770018,0.0009012635,0.001265796,1.7885078e-05,0.0020367832,0.00024708256,0.00036907448,-0.002098094,0.00020470471,-0.002572865,-0.002162438,-0.0013299057,0.001311094,-0.0010613979,
-0.001053463,0.001171688,-7.8585418e-05,-0.00022676164,0.0044508678,0.00053163009,-8.3574945e-05,-8.1358949e-05,-0.00035536772,-0.00071408468,0.00047089632,0.0026783501,-0.0009671217,0.0015873867,
0.00075411529,0.00022690815,-0.0017548515,0.001972201,0.00052143857,-0.00015641395,0.0013643338,0.00063000668,0.00056763562,-0.00015432034,-0.0010639309,-0.00071590457,0.0016270361,-0.001081918,
0.00063107484,-0.00027151467,0.0042810891,-0.0018377006,0.00031096205,-0.00029352745,-0.0011037464,0.00072825295,0.0004672051,0.0011040387,0.0019737045,0.0033877841,-0.00079184732,0.0012908055,
-0.00076038385,0.00093856933,-0.0033455915,-0.00076269578,-0.0023815154,0.00086230911,-0.00023473746,-0.00031652105,-0.00044881684,6.094106e-05,-0.00194338,-0.00085620987,5.1176794e-05,0.00064059292,
0.00083976436,-0.00048148364,-0.0025558714,-0.00090538029,0.0012136966,0.00036831625,3.0452369e-05,-0.00047675868,-0.00067903045,-0.00063906149,-0.00015201017,-0.0006781611,0.0030477831,1.8678505e-05,
0.00079991832,0.0023378394,0.0018058669,0.0017885245,-0.0023461725,0.0031312149,0.0010558262,0.0013258468,0.00019319303,0.001362402,-0.0016746876,0.0045379584,-0.0033953368,0.0031849222,
-0.003085267,0.0010889186,-0.00075581507,0.001915154,-1.8881346e-05,-0.00082909905,0.0008163923,-0.00272623,-0.00074955819,-0.0006333422,-0.0019876065,-0.0014044688,-0.00075469447,-0.0010247726,
-0.0016818246,-0.0017199739,-0.0037665289,-0.0014532768,0.0019488585,-0.0025952672,1.7704905e-06,-0.0019413767,-0.00044415824,-0.0016513882,0.00012527923,-0.00074701824,0.0027970082,0.0014543146,
0.0033167316,-0.00044800997,0.0025433087,0.00081763056,-0.00074067656,-0.00020041984,-5.3538457e-05,0.0029057214,0.0012406908,0.00068430015,-0.00076077808,0.00010330261,-0.00015404993,-0.0014948894,
-0.0027955871,-0.00077035552,-0.003485095,0.0018313665,-0.0003018976,-6.2189501e-05,0.00069019661,-0.0033042175,-0.00034130759,0.00042578344,-0.00071514938,-0.0036938693,-0.0001528768,-0.00021576975,
0.00084620812,0.00056695341,0.0018520369,-0.0012469238,0.00042535009,0.00042744804,0.00017050257,0.00098333325,0.00062435939,4.3452088e-05,-0.0011807456,0.001897023,-0.001649161,-0.00050277567,
-0.030357105,0.015671804,-0.01340446,0.02491992,-0.0040505545,-0.029292457,0.016002203,-0.080966581,0.012557497,-0.037878034,0.0199962,0.0048571803,0.0045487349,-0.013787681,
0.038839561,0.045166382,0.055206621,-0.0047460969,-0.019906507,-0.0074491453,0.022000936,0.0086383749,0.0060059453,-0.00043138256,0.0026110305,0.040954446,-0.0040402502,-0.035653089,
0.00025169715,-0.02399763,-0.0035398831,-0.013648912,-0.0065738436,-0.021754784,0.019137617,0.0098845293,-0.017121743,-0.01716707,0.001888336,-0.012611059,-0.016677994,-0.0094314666,
0.0030876439,-0.008878941,0.010085975,-0.027136268,-0.011250045,0.0076620873,-0.0081855698,0.011991545,-0.0020352718,0.012942972,0.0097137984,-0.01208899,0.0092112049,0.026768927,
0.016849961,0.0006606998,-5.8081083e-05,-0.023637983,0.0016894691,-0.0043963999,0.0015917125,0.031675029,-0.0088030957,0.0027613649,-0.0050100533,-0.0065345526,-0.0049517373,-0.035108229,
-0.028765181,0.0069221941,0.019912203,-0.0091823206,-0.013660837,0.013037008,-0.015717139,-0.027979239,-0.01171457,0.029390089,0.012539207,0.010923912,-0.011156216,-0.011078069,
-0.00174696,-0.00094067347,0.041879615,-0.028267963,-0.013052752,-0.010599969,-0.01750458,0.015553806,0.013185746,0.0099985102,0.011309709,0.0073113682,-0.044843527,0.045865119,
-0.016925832,0.01225304,0.038942393,0.014449913,0.015315806,0.022326297,-0.0020170453,-0.023244946,0.00547826,-0.0073544654,-0.033823112,0.021821467,-0.015313916,0.0022132872,
-0.0080867254,-0.051433656,-0.09516892,-0.089114178,-0.044012134,-0.043985887,-0.0066181697,0.017084464,-0.034754881,0.045005139,-0.02017521,-0.05709021,-0.038930173,-0.0025498006,
0.018126141,0.01232801,-0.019888654,0.018841897,-0.012282752,-0.0081340155,0.0051781968,0.015733987,-0.02086342,0.0075343289,-0.002128182,-0.01872705,-0.0098423834,0.028963138,
0.013820289,0.020560935,-0.0015019165,-0.013266577,0.045742796,-0.0078827461,0.00066146581,0.0092931312,0.01842597,0.011933267,-0.013631958,-0.0044946634,0.0039762737,0.031611556,
-0.012081692,0.0088536631,0.029828915,0.024138156,-0.0090146502,-0.018925149,0.00040074195,-0.010673377,0.0028775849,-0.0010370869,0.0013641365,-0.0055011442,0.0077236133,0.012484702,
0.021576665,-0.0072428833,-0.009124397,0.010523129,-0.022245767,0.0075625209,0.001179564,0.026507699,0.00090598687,0.012155787,-0.0064967927,-0.030715443,0.011030014,-0.018762037,
0.039265441,-0.0197186,0.010775878,-0.022919808,0.025246719,-0.013693152,0.01176435,0.023504483,-0.0022997785,-0.018952544,0.0097836691,0.021892416,0.0030153667,-0.0062041583,
0.091121749,-0.0029699531,-0.099214065,-0.060049879,0.066541703,-0.018961882,-0.0055998189,0.059775705,0.016750047,0.059964048,-0.031748707,-0.020833087,-0.010986145,-0.029406137,
0.44970642,0.25252043,-0.33314777,-0.0062331498,0.058827672,0.2781344,-0.12611031,0.35587212,-0.042002027,-0.13930127,-0.11208252,-0.037651113,0.15597697,0.1434846,
-0.011940874,0.0020493499,0.0025409964,0.0094726297,-0.002084911,0.0050395446,-0.0032268426,0.0024255271,-0.0002035122,0.0049580176,-0.0027002525,0.0092053078,0.0018079486,0.012897141,
-0.18347572,-0.1109589,-0.44883234,0.0074173189,0.043244216,-0.024885174,0.0040513423,0.15637882,0.046260749,0.057443315,0.37901618,-0.42590256,-0.32309379,0.34244914,
0.012856781,-0.0025785525,-0.017260679,0.0019474718,0.00036400693,-0.0044737853,0.00058187356,0.0098296773,-0.0015685783,0.0020765687,0.0040153912,-0.0024108926,0.017700402,-0.0014617719,
0.0061990587,0.001930608,0.019321271,0.0061918879,-0.022620373,0.0018538568,-0.0021834126,-0.00035933615,0.0053647903,0.0073533126,0.0040653696,0.0065670274,-0.0015672914,0.014135898,
-0.0086142617,-0.00050767,0.0072366897,0.0038072402,-0.0038571601,0.0010926691,0.002010546,-0.0024308568,0.0024979213,-0.0023275631,-0.0013142909,0.0040663716,0.0029939106,-0.0063378818,
0.054902776,0.13693789,0.072268461,-0.13379242,0.068779671,-0.10673439,-0.023201685,-0.036569498,-0.036620596,0.0025598496,-0.028109562,0.060933457,-0.16655523,-0.026522611,
-0.06276605,-0.061244805,0.033654838,-0.087422355,0.019699601,-0.02875117,-0.019818408,-0.15996274,-0.0095919653,-0.085468072,0.073533226,-0.088965745,-0.26164392,0.036648902,
-0.033355503,0.13487153,0.54031773,0.3595356,0.029491752,0.014441207,0.036736006,0.041555855,0.10430833,-0.18843945,-0.16572135,0.06449096,-0.058074986,0.10694772,
0.023405339,0.035228777,0.05097587,0.034284286,0.026534798,-0.063747817,0.0055822281,-0.021101304,-0.028202627,0.0021862155,-0.00098599928,0.021027546,-0.039416365,-0.0015840846,
0.18067656,0.066221543,0.068531772,-0.18080018,0.078658695,0.0056054803,0.0053914801,0.045459074,0.043804418,-0.002683839,-0.0060490607,0.06914414,-0.16972643,0.035864526,
0.033323457,0.045852998,0.037290552,0.052363897,0.0076345924,0.011417285,0.0095828256,-0.0047173293,0.022509083,-0.0085958227,-0.033136212,0.009302231,0.049391341,-0.032537982,
-0.015394109,-0.023884848,-0.041693844,0.04952853,-0.012838089,-0.0042936337,-0.0044196292,-0.0084499565,-0.0079126867,0.005891317,0.014104045,0.015291896,0.067873766,0.037773155,
-0.0082547475,0.0023305787,0.0045775166,0.018063993,0.085758504,0.043818909,-0.016325407,-0.026067661,0.0031554019,-0.0093352044,-0.028590569,-0.0084696672,-0.016960607,-0.012726639,
-0.051609245,0.002446441,0.0050084724,0.041551004,0.07642797,0.015623213,0.010856973,0.057469244,-0.014244657,0.013699212,-0.014377931,-0.011312164,0.035009524,-0.061552759,
-0.034397395,-0.028287291,-0.02651486,0.20320637,0.020764396,0.0074601951,-0.026227927,0.062522599,0.015040681,-0.045332443,-0.015320401,-0.0010214004,0.15383796,0.11479631,
-0.031367811,0.0071243638,-0.0064903547,-0.015573508,0.042601524,0.027915495,-0.012059221,-0.041351769,-0.0057570479,-0.025663825,0.02828495,-0.016563782,-0.012085126,0.029675341,
-0.0029896734,-0.056833259,-0.017359606,0.10340967,-0.038008321,-0.058788082,-0.00066459243,0.013655626,-0.00098339324,-0.015870277,-0.034879721,0.007459046,0.068488534,-0.041524956,
0.045243175,-0.023518206,0.069255731,-0.021854321,-0.010913584,0.017254152,-0.013176502,-0.034050551,0.036715173,0.021416932,-0.00060120407,-0.037447638,0.0044350887,0.049364671,
-0.10943164,-0.032261267,-0.070800826,0.09413299,-0.0036466135,-0.0079830327,-0.0014724444,0.001467627,-0.01154085,0.018519951,-0.0069657941,0.038996069,0.042467624,0.1786315,
-0.027891466,-0.013247137,0.0093694134,0.031705441,0.0093140737,-0.01753308,0.0048439519,-0.040232778,-0.0039097677,-0.011665434,-0.020975461,0.033109768,-0.011978579,0.00044225517,
0.00993878,-0.0046924556,-0.030909332,-0.026351493,0.022748403,-0.017150072,-0.012747173,0.012936988,-0.014169827,-0.0241143,0.004935153,-0.0750842,-0.029188694,-0.036044858,
0.0024393568,-0.0001231561,-0.032464462,0.077162935,-0.057671038,-0.031526347,-0.0088149982,-0.024033073,0.036950394,-0.012132517,0.010236198,0.074263085,0.050791646,0.072532476,
0.0033284916,0.0047720808,-0.0032584863,0.0011746111,0.0014091528,-0.0012177977,0.00082276332,0.00028799225,-0.00077757783,0.0039078923,0.00048497412,-0.0019775834,-0.0051651694,-0.00080544685,
0.007226584,0.0049851025,0.00020161416,-0.00055882006,0.0041702185,-0.0030171625,0.00012797539,0.0016435898,-0.00029167439,-0.0026906153,-0.0041466061,0.0042908602,-0.00020422418,-0.0032741864,
-0.0026035072,-0.0013306769,0.0043343018,0.00091008157,-0.0039447355,-0.00055880564,0.0006433704,-0.00079972106,-0.00037511556,0.00040432269,0.00033560386,0.002799356,-0.0010360968,0.0014244188,
-0.002345471,-2.089787e-05,-0.0012218785,0.0045585631,-0.003132002,0.0016904442,-0.0021524932,-0.0002522166,-0.0014397953,0.00032467852,-0.0004919954,0.0013399869,0.0055536937,-0.0020267484,
0.00014614997,-0.0017395773,0.00063874179,-0.00015291466,0.0017540699,-0.00041176428,0.00068446223,-0.0021350286,0.00046048475,0.00032365032,0.00069498025,0.0024664815,0.00041920159,-0.0017315904,
-0.0025278801,0.0016774673,0.0005830151,-0.0095246672,0.0040484129,0.0018929554,-0.0021408095,0.0017393568,-0.00062652027,0.0032953524,0.0015134617,-0.0019022575,-0.0075509404,-0.0052790395,
0.0017078032,0.00070045613,-0.00075978372,-0.0012254948,-0.003699951,-0.00037773131,0.0012860839,-0.00098890215,0.0009130683,0.0042599237,0.00085206796,-0.0042421902,0.00051390937,-0.0014135203,
0.00019836552,-0.0018797181,0.0003075537,0.0029854062,-0.0044554456,-0.0012440251,0.001282373,-0.00015615311,7.9350399e-05,0.001576273,-0.00034798385,-0.00043877817,-0.0044749385,-0.0029183017,
-0.0017268582,0.0011283545,0.0014947731,0.0043281666,-1.7740449e-05,-0.00041705392,0.0014180009,-0.0012125811,5.8469301e-05,-0.00084987536,-0.00165195,-0.0041581616,0.0022791073,-0.0034129795,
0.0021062642,6.2542826e-05,0.00063195321,-0.00083033458,-0.0044149272,-0.0012001866,-0.0015562426,-0.00054661936,-0.00076347057,0.0020884042,0.00014460502,0.0011417181,-0.005463392,0.0015183766,
0.0021890547,0.00099234586,0.0018375408,0.0026033598,0.0018159804,-0.00066265478,0.0018768727,-0.0020278987,0.0030260774,0.0012498612,0.0012171694,0.001602642,0.00089376318,-0.0036935019,
-0.0024641731,-0.0012865157,0.0036588149,0.0024027596,0.001518355,-0.00031217738,-0.0018807784,-0.00077534654,-0.00089794046,-0.0013597303,0.00085501483,0.0022389129,0.0027092382,-0.0014735832,
0.0020104471,0.0013343944,0.0014759785,0.001989882,-0.001400284,0.00037887194,0.00068173368,-0.0025856216,0.0023038381,-0.0021365219,0.0017759213,0.00042338876,0.0026799619,-0.00025846951,
0.0019364969,-0.00043645306,0.00076452289,-0.00016449545,0.00039996669,-0.0011503773,-0.0029967554,0.0017975424,-0.00058673289,-7.5339342e-05,-0.0013149377,0.0042961043,0.00075362932,0.0028617045,
-0.11840085,-0.026568249,0.084530351,0.067953863,0.03947555,0.020437218,-0.028641146,-0.04192916,0.0035940356,-0.050232649,0.022983015,0.075206427,0.038474979,0.051057335,
0.023065587,-0.013432275,0.083790956,-0.046960254,0.011813893,-0.035665133,-0.012239508,-0.04885187,0.014310787,-0.02622929,0.0076826885,0.05044225,-0.049854379,-0.020282641,
0.050115102,-0.00059353227,-0.036883261,-0.045614362,0.0076140042,-0.019950145,0.014506843,0.015497086,0.0063846459,0.034076374,0.0079511346,0.0030172275,-0.011739203,-0.021633857,
-0.00914967,-0.032245098,-0.033572478,-0.014664468,0.0067065359,-0.026391116,0.012320056,0.007125695,-0.010545967,0.020901656,0.0050388291,-0.00050211922,-0.025967024,0.020494576,
-0.012843539,0.00079651931,0.0074101329,0.069677108,-0.049471509,-0.022423615,0.0097992208,0.010130274,-0.0020619703,-0.012426757,0.0063854963,-0.0067777118,-0.0048731051,0.036978,
-0.017103775,0.028047798,-0.030091711,-0.027125645,-0.0074778166,-0.050402431,-0.0052923948,0.0036524497,-0.020418073,-0.036022956,-0.014481261,-0.035103227,-0.037873813,0.011365529,
0.0050752541,0.040702295,0.038785928,0.14129836,0.024468239,0.045507218,-0.013876124,0.0029193536,0.019961288,-0.017352148,-0.052659989,0.09137691,0.19958957,0.014507688,
0.029393384,-0.0027281501,-0.044298226,-0.029870786,-0.057045825,-0.015362354,0.009569635,0.018750831,-0.0059781555,0.043211193,-0.027077029,-0.03101738,-0.032843197,-0.0093163718,
0.059158622,-0.027218005,-0.018126823,0.048976212,-0.080153829,-0.010047753,0.010400972,0.026382331,-0.040049164,-0.011620456,-0.023783756,0.091101457,0.022686726,-0.069640638,
0.031252094,-0.012425045,0.057006701,0.0092053304,-0.002397842,0.016938316,-0.0093052266,0.044186268,-0.016338714,-0.03259827,-0.0082515017,0.024512344,-0.02402782,0.028116279,
-0.062291892,0.028654503,0.027284697,0.043074215,-0.0369421,-0.038294085,0.015760429,-0.00049196197,-0.010640385,0.047537944,-0.049445246,0.11413626,0.045378356,0.041727622,
0.0066989276,0.0027309233,-0.053139827,0.0099015781,-0.00035402642,0.025314249,-0.020942684,0.036577632,-0.0062722986,-0.0081672275,-0.018196106,-0.067247514,-0.025811084,0.054021664,
-0.0089964658,0.00085710223,-0.0061976288,-0.019062122,0.031747597,0.020592519,-0.011731087,-0.0013502837,0.00096060945,-0.01134896,-3.9938116e-05,-0.028315577,0.006593732,0.0070932638,
0.011174665,0.011316674,0.034917328,0.049925226,0.059076773,-0.0013737251,0.014372054,0.0071369889,-0.0023260071,-0.017015196,-0.010107309,0.038927851,0.10269135,-0.013945756,
0.18045537,0.098191032,-0.077581166,-0.097024843,0.040215339,-0.040021155,0.0978984,0.024593097,0.014816384,0.019188729,-0.045757544,-0.051570527,-0.085727899,-0.055802127,
-0.016777605,-0.031730736,-0.020663238,-0.0067441271,-0.056251175,0.032264672,0.008844821,-0.022830842,0.021841574,-0.01567954,-0.0087904639,-0.059567308,0.034440284,-0.0089139358,
0.00071581307,0.00049837998,-0.00022932813,1.4368341e-05,0.000893534,-0.00034581149,0.00013435007,1.1961357e-05,-0.0002348847,0.0003868811,9.0563931e-05,0.00018615181,1.2256928e-06,-0.00012486731,
-0.091799218,0.11735246,0.55825682,0.38880186,0.028520235,0.017626232,0.016198966,0.046233773,0.093008415,-0.19784118,-0.16401357,0.061963875,-0.053020394,0.12341949,
-0.00091461231,-0.0039137882,-0.0066154569,-0.0041969648,-0.0026608934,-0.0030904785,0.00011177108,0.0051032705,0.00047928625,0.0043239053,0.0039410154,-0.0062281904,0.0044600756,0.0015325815,
0.001202731,-0.00013873002,-0.00031042942,-0.0040722516,-0.0014290456,-0.0036463436,0.0011210118,0.00060591297,0.00016928064,0.0010565636,-0.0014058412,0.0046613685,0.0065872878,-0.0087287555,
-0.001653542,0.0036631759,-0.00046307634,0.000400433,-0.0010402708,0.0004794169,0.0018679963,-0.0022826998,-0.0039905997,-0.0016969351,-0.0048616382,0.0006553894,-0.00050896094,0.0024409358,
-0.0060404966,-0.030573239,0.047605474,-0.19287473,0.13796575,-0.011807431,-0.073379447,0.057862459,-0.04093605,-0.012505477,0.030869553,0.20404679,-0.030101848,0.22482543,
0.032788863,-0.017714241,0.004017587,0.0014743299,0.055843434,0.048156266,0.041488668,0.036147542,-0.026760314,-0.029890809,-0.054833783,-0.044149856,-0.022055026,-0.0066682326,
-0.10198108,0.10077897,0.60828316,-0.29016472,0.27435324,-0.04805352,-0.15360794,-0.11995368,0.11297218,0.009826476,0.084732106,0.26824342,-0.42147118,0.26172831,
-0.00045946582,-0.050093465,-0.011260163,-0.060950816,0.031572091,0.0052327673,-0.01046983,-0.019526698,0.019238925,0.0058324491,0.042030206,0.11000738,0.054456173,0.098366162,
-0.029613394,-0.037044392,0.014815855,0.026024907,-0.019807483,-0.015093336,0.0021470475,-0.0041418807,0.048693593,0.015406722,0.017845091,0.089861432,0.11846167,0.04785621,
0.013083327,-0.011241624,0.033230168,-0.029855729,0.019756775,0.010856914,0.014650716,0.018244727,0.0014437562,-0.00074823128,-0.0091255614,0.040028621,-0.052577408,0.035494526,
-0.032670549,-0.016138348,-0.0098362276,0.027965274,-0.069663282,0.010998117,-0.011287441,-0.028246024,0.0087198628,0.035036483,0.013151594,-0.016489483,0.0031752205,-0.014938809,
0.035972793,0.024360791,-0.059191324,0.084654706,-0.0039501229,0.0010482657,0.044909404,0.043467582,-0.000886074,0.013372575,-0.0056561015,-0.056319112,-0.016649987,0.019195897,
0.0020447028,-0.011421624,0.0024127118,-0.0010464265,-0.0033781103,0.00477809,0.010930894,-0.0097821535,0.019922661,-0.0033540017,0.01275335,0.013810697,0.0065583322,0.053956662,
-0.012060864,-0.04460568,-0.0067905235,0.083806922,0.0067360954,-0.029271949,-0.0045920651,0.044922638,-0.022971413,-0.017594288,-0.028674626,0.039752154,0.088572503,0.0052675782,
0.029357344,-0.001664434,-0.043624042,-0.019799009,-0.0083219904,0.0022356017,0.0010592109,0.015013978,0.0020883129,-0.0017287937,-0.01149306,-0.0099735278,0.021220618,-0.023158239,
0.043250935,0.036011765,0.0093512121,0.050063927,-0.019075533,-0.015547552,0.018781984,0.025116642,0.016104211,-0.037531725,0.044232976,0.057237727,-0.037963422,-0.062157509,
0.018264748,0.047674591,0.0015579628,-0.06628852,-0.10926658,0.0086124929,-0.044398588,0.035161574,-0.042365556,0.033304798,0.0061863187,-0.078671681,0.031334125,-0.11886669,
-0.0014644147,-0.0080357202,0.047785751,0.012696105,-0.040402013,0.0043533426,-0.0072751376,-0.067560388,0.018825021,0.05618808,0.020267753,0.030892146,0.031512612,0.072219556,
-0.0090895813,-0.0045363872,-0.029614003,0.067326208,-0.0093243462,-6.1182836e-05,-0.0080446075,0.0051498891,-0.016800342,0.0055156875,0.011513033,-0.0089634388,0.010866629,-0.032825713,
0.0040743608,-0.021533903,-0.012090191,-0.008215161,0.014972473,-0.016109738,-0.00096576621,0.020691867,-0.010970814,0.028405932,0.0071273403,-0.00010427395,-0.005764171,0.017503211,
-0.021795042,-0.023174841,0.037924689,0.038524193,-0.02030209,0.038925826,-0.02366491,-0.033370245,-0.022560878,0.0049206468,0.024697018,0.010310957,0.010035573,0.028988694,
0.0053930913,0.0018275525,-0.003707367,-0.00084514674,-0.00055652564,0.0044771548,0.00086677044,0.0010605591,0.00073657274,0.0014360976,0.00014887044,-0.00039092142,0.0033431654,-0.0011895239,
-0.0021644381,0.0029369956,-0.0018889378,0.0030145001,-0.00029252306,-0.00079935802,-0.0017882687,-0.00095091062,0.0019636784,0.00041578812,-0.0030848836,-0.0012431426,-8.284953e-05,0.00071887525,
0.0023525026,0.002393045,-0.0023121691,-0.0059301073,0.0013841511,0.00026168393,0.0012276581,-0.0010834967,-0.0016287398,-0.00060009192,-0.0013389711,-0.0019747432,-0.002750221,-0.0023400647,
-0.00033267916,7.2905409e-05,-0.00013817113,0.0023232421,0.00014612596,-0.00067073667,-0.0011416226,-0.00083149794,0.0011068656,-0.00032454549,0.00070670982,-0.0017026484,-0.0011603275,0.00062888796,
-0.0016630166,-0.0017481974,0.0020444828,-0.0021183686,0.00048016489,0.0010628652,-0.00010260886,0.001329141,-0.00084760023,-0.0017123729,-0.0001430124,0.00054540887,-0.0015000604,0.0028205059,
-0.0018411878,0.00067923088,0.00082851365,-0.0017179957,0.0014711322,0.0035065378,-0.0011224948,0.0017602977,0.00073765196,-0.001152011,-0.00093635456,-0.0009140187,0.00062695282,0.0030086971,
-0.0021872021,-0.0035565757,-0.0010606745,0.0038490363,0.0042958934,-0.00077488943,0.00040785686,-0.0026052832,0.0024779021,-0.0037179182,0.0016714233,0.0021538247,0.0027655756,0.0018944836,
0.0014959768,0.00095323998,-0.0011256718,0.0013147008,0.00048592922,0.0022604126,-0.00063186782,-0.00060058669,-0.0007313134,0.0015914758,-0.0024142732,3.0881307e-05,-0.00047203389,-0.00062565388,
-0.0011151634,-0.00046515462,0.0039952819,-0.0053179804,0.00045467196,0.0019139903,-0.0020106119,0.00017030755,-0.00090336194,-0.00028669432,-0.00059309477,-0.00023403292,-0.0045871589,0.00040411114,
0.00016749747,-0.00015736703,0.00046094306,-1.7814127e-05,0.0034298921,0.00050611405,-0.00063241767,0.00015542781,0.00013638479,-0.0012128985,0.0013008635,0.0079329815,0.012741092,-0.0030615803,
0.00087765419,0.00064105166,0.0001274946,-0.0023482655,0.0012946008,0.0018558792,-0.00093613738,-0.0014819583,-0.003174763,0.0016486329,-0.0004735584,0.002149193,0.00038521388,-0.00041626864,
0.0024428187,-0.00012166513,-0.001897964,0.00064244562,-0.00051798236,0.0012465111,-0.0023471684,0.0015805727,0.001281793,-0.0025116364,0.0011933316,0.00098789255,0.0018047222,0.0023133909,
0.0017655007,0.0002893957,0.00083161372,-0.0038636282,0.00035994188,0.0012335194,0.0011934451,0.00095611593,-0.00096335256,0.00052547337,-0.00045315732,0.00032690953,0.0017833282,-0.0019734331,
-0.0010371843,-0.001739922,0.00010768828,-0.00049825046,-0.00052154154,-0.0010330066,-4.5332307e-06,-0.00084534602,0.00052362461,0.0014619983,0.0010257809,-0.00093599515,0.0018348608,0.00083456893,
0.039883486,0.0029908618,-0.00014183278,-0.067982325,-0.037922107,0.02151283,0.037023672,-0.061427913,0.018888135,-0.0097478967,-0.0061564137,-0.037191332,-0.11233421,-0.017322775,
-0.04793619,-0.046313256,-0.016653173,-0.019946085,-0.021935512,0.0016315717,0.0027111229,0.0059793832,-0.0010168447,-0.0048366816,0.014865083,0.038180118,-0.037877786,0.0019284967,
-0.0022743864,0.035592127,0.026708634,0.005679183,-0.044068931,0.014075607,0.0041643707,0.017255128,0.0019660526,0.025988564,-0.011540468,-0.011628334,0.0052834138,0.012753206,
-0.011829369,0.0081210372,0.011390269,-0.034333976,-0.0082949799,0.012451533,-0.0070725984,-0.039722492,-0.0053718559,0.01816244,-0.017163487,0.022807796,-0.015160457,0.017622412,
-0.032682175,0.0094379658,0.056303531,0.026811396,-0.017848689,0.004118843,-0.01550952,0.03281377,-0.0045224309,0.0016146592,0.01044173,0.015129908,-0.027580565,-0.052597638,
-0.0058996974,0.032180285,-0.011691487,-0.032278789,-0.0098340591,-0.0051380582,0.008237868,0.0001320915,0.0056372437,0.009591892,-0.025108437,-0.026316878,-0.03004983,-0.041037005,
0.010586884,-0.029207971,-0.013857179,-0.01273444,-0.047355551,0.0031976417,0.0061788195,0.036683626,-0.012503489,0.050413035,0.016190548,0.0012840865,-0.037378597,0.043808842,
0.018120339,-0.0012386437,0.038506347,0.037441926,0.011209788,0.001219573,0.010496388,-0.0068346736,0.0070512698,0.013856837,0.012030573,-0.027729065,-0.0017055867,-0.0060498054,
-0.052391063,-0.03727108,0.0015323218,-0.018338703,-0.024074116,0.014622172,0.0014314769,0.073574229,0.0022751272,-0.089945524,0.051326822,-0.0038759536,0.015484527,0.010949207,
-0.031673729,-0.009857156,0.055663428,0.13212591,0.041517164,-0.0049933731,-0.02069831,0.056952504,-0.032756333,0.0021915174,-0.029185397,0.0078432598,0.068228916,-0.04719932,
0.036160083,-0.058571758,-0.027043227,0.017424395,-0.03263262,0.0085054913,0.01009175,0.022907096,-0.0083774668,0.066360774,0.05366485,-0.012323873,-0.023000381,0.014348908,
-0.02912778,0.015879221,-0.017179669,-0.011645144,-0.026464625,0.0043940124,0.0018563655,0.023863255,0.010958849,0.021991707,-0.022390866,-0.00072247811,-0.046902945,0.018568117,
-0.037699464,-0.0049305459,-0.010040128,0.032631036,0.0026213085,-0.0053039193,-0.0074655513,0.0071463229,0.0081006808,0.0023513594,0.0045350934,-0.025418723,0.00090405158,0.037368676,
-0.037943536,-0.035212249,0.0081291505,0.054903831,-0.022181515,-0.0035144722,0.0019646189,-0.0098645215,0.0069029204,0.018056465,0.021951512,0.036347039,0.02125436,0.054752739,
-0.0023863775,0.0014138516,0.004706771,0.001345345,0.0023147463,-0.0027014535,-0.0023873117,0.0033177821,-0.0018267207,4.7985186e-06,0.000759403,0.0077571438,-0.0049266396,0.0025153497,
-0.35211198,0.10582193,0.17750742,-0.1512515,-0.20346056,0.2759308,-0.16845806,-0.35027047,-0.16610814,0.23317521,0.14932136,-0.45428057,-0.58313335,0.40807077,
-0.0039964759,0.0037162676,-0.0059284637,-0.0066805678,-0.016776254,0.0012054131,-0.0044690489,-0.00062277775,-0.00096284961,-6.8595981e-05,0.0010779636,-0.028403391,-0.00042555278,0.025886062,
-0.10016026,0.10453646,0.59652575,-0.29529074,0.27098427,-0.04755737,-0.14874476,-0.12576558,0.11498375,0.016156329,0.081326518,0.26013323,-0.42907736,0.25873079,
0.00060489378,-0.002570489,0.0045247837,-0.0013595677,-0.0027086693,0.0040322142,-0.0015987766,-0.0033185452,-0.0025781928,-0.0029110993,0.0034372955,0.0039623464,-0.0028121985,-0.00033613128,
0.010297612,0.0014837704,0.00085904276,0.019354315,-0.0027476131,-0.0081101067,0.0070765945,0.0010612235,0.0012850949,0.0041163866,0.0026463337,0.0046422422,-0.0067218044,0.0077905734,
0.00063615595,-0.00094050488,-0.0026650125,0.0033790213,-0.0022376837,-0.00090893755,-0.0017663738,0.0065306822,0.0020433705,-0.00094331554,0.0016130753,-0.00056620159,0.002194808,0.00093100062,
-0.015543806,0.064961285,0.047349678,0.038937715,-0.043463408,0.036157401,0.0091062174,0.014672227,0.029937641,-0.031106799,-0.0092974755,0.06358048,-0.031464112,0.071531562,
-0.18243397,0.0015476454,0.11322179,-0.10254148,0.055568609,-0.00023933802,-0.06965489,-0.19629881,0.035166385,-0.047106313,0.058362129,0.1153636,0.026292006,0.045313457,
-0.37859021,-0.61381819,-0.34708088,0.050234191,-0.17304631,0.23702765,-0.28387382,-0.083336856,-0.042124772,-0.29474529,0.340004,-0.56988055,0.64981219,0.068912371,
0.024323787,-0.0057123055,0.038837303,-0.14042219,-0.010546937,-0.00371708,0.0086561272,-0.034400699,0.006281206,-0.0015791316,0.023974387,-0.053686838,-0.064936048,-0.045507807,
0.028542646,0.1279894,-0.17286732,-0.12811053,-0.040824781,0.083162363,-0.0095801597,0.067404418,0.010774939,-0.0087821264,-0.029156368,0.0046280433,0.12072859,-0.022432221,
-0.027232048,0.026302797,0.058651624,-0.0042201317,0.031842138,-0.0057954554,0.015333259,-0.030392215,0.00046930601,-0.013259503,0.005583657,0.061018058,0.0068039843,0.0034321199,
0.011354184,0.028238962,-0.0029265656,0.10857869,-0.0334059,-0.0012631187,-0.0098229674,0.018140677,-0.033481208,-0.012160449,0.0057135315,0.010970358,0.01124382,-0.0021610862,
0.015591784,0.014338332,0.016027485,-0.034431432,0.091505601,0.0047138411,0.012683398,0.013666751,-0.0076700014,-0.022248796,-0.039172875,0.0091576131,0.034532455,-0.027396049,
0.028633026,0.0088739598,0.034563023,-0.061592487,0.09764348,0.015268765,0.0049379682,-0.018947003,0.016543663,-0.05406333,-0.017959788,-0.038101498,0.079538295,-0.072572222,
-0.022546288,0.069509496,-0.010438424,0.013963872,-0.043249929,-0.0062648743,-0.0024781555,-0.024177395,0.019917506,0.021468533,-0.031257133,0.031469615,-0.017292332,0.028882319,
0.017969778,0.020712196,-0.0090822418,0.020954088,-0.010228015,0.012196507,-0.00559916,0.017008459,0.0040180482,0.048197184,-0.0086327307,-0.039031045,0.0094156362,0.0040759478,
-0.020933452,-1.2717641e-05,-0.0012984563,0.029630888,0.13413218,-0.057669096,-0.011542894,-0.05063284,-0.0076398542,-0.10674316,0.043362954,0.029427373,0.041937964,-0.062898633,
0.031448681,-0.015878875,-0.0062162014,-0.047672245,-0.0088841901,0.0092358774,0.03661312,0.057281889,-0.032531564,0.03056479,-0.0062799512,-0.0015272077,-0.1249947,-0.016205693,
0.025677327,-0.025662731,0.036642844,0.051410173,-0.025025355,-0.01575237,0.038387402,0.00062457805,-0.031824876,-0.010373844,0.10321313,-0.11907717,-0.042588333,-0.022599625,
0.011738883,0.016920383,0.045335358,-0.028804829,0.047774655,-0.0030278992,0.0063423318,-0.012922364,-0.020255165,-0.01076964,0.016521131,0.012497311,-0.0056663068,0.0063593181,
-0.018301588,0.016810398,0.01918307,0.080071548,0.009956209,-0.0014779845,0.011537368,-0.0099124449,-0.012719963,-0.01732186,0.014393606,0.0068875696,0.091356116,-0.042708467,
0.015736518,-0.023079488,-0.022808332,-0.062210055,-0.022324504,-0.024733516,0.020712544,-0.015490226,-0.0033320483,0.03966724,0.00026976651,0.054650227,0.0026165392,0.013075144,
-0.0023884794,-0.0009764437,0.0034359951,-0.0050178422,0.0013594149,0.00067179427,-0.0003159184,-0.0021925155,-0.0019274388,-0.0033162086,-0.0011365008,-0.0056963829,0.00051615686,-0.0014243881,
-0.0034512679,0.0090707652,-0.0054102821,0.0025530719,-0.0011330068,-0.00019286317,-0.0034953329,-0.0014199163,0.0034455774,-0.0018605262,-0.0073071877,0.0064229953,0.0069912181,0.0041275589,
0.0002020008,-0.0033905241,0.00028922305,0.00031115943,0.0022243804,-0.00028697233,0.00087897869,0.0016517149,6.4449856e-05,0.001291494,0.0023506316,0.0035524772,-0.0013997248,0.0038953441,
-0.0031934453,-0.00042102002,0.0012856613,0.0043009025,-0.001747528,-0.0001140103,-1.6854853e-05,-0.0039074694,-0.00079497465,-0.0020664023,0.0023826108,-0.0048505685,0.00049148888,-0.0031730843,
0.0037940335,-0.0021176535,-0.002663872,-0.0015291096,-0.0010641996,-0.0010950477,0.00064637397,0.0025661507,-0.00044840455,0.00014076653,0.0013016585,-0.0023525639,0.0005917938,-0.00076854983,
-0.0038559548,0.00078413204,0.0023206549,-0.0031835567,0.0055563207,0.0035149277,-0.0022387042,-0.00028940825,0.00020871546,-0.0027509663,-0.0031805404,-0.0047804625,0.0027756872,-6.1223796e-05,
0.0022076874,-0.0021357071,-0.0052353553,0.0029652332,0.0027239361,-0.00034063278,0.0017981922,0.0037920592,-0.00049438113,-0.0011136292,-0.0032179122,0.00037075677,0.0021391898,0.00050247756,
-0.00071993149,-0.00074657694,-0.0016910634,0.0017064014,-0.00052518584,-0.0013100624,-0.00092558212,0.0012393788,-0.0004994704,0.0012999206,0.0022880864,-0.0018986461,0.0061658922,-0.00019280973,
0.0024395742,-0.0034799724,0.00058308027,0.0018080206,-0.00056695434,0.0011579925,0.0016468021,0.0020806825,-0.0009833068,0.0048379463,0.00075404803,-0.0034506868,0.0022460216,0.0043659699,
-0.00087958938,-0.0030786454,0.0013579392,-0.0034608186,-0.002365917,0.00074753334,0.00018820613,-0.0017481671,-0.0016107525,-0.0011667804,0.0027440736,0.0087214038,-0.003612334,-0.0025475489,
0.0034165685,-0.012123544,0.0034245709,0.0049566417,0.0038235121,-0.0036157,0.0013836703,-0.0015307793,-0.0028169788,-0.0044704475,0.0091137571,-0.0069104791,-0.0035284822,0.00045002377,
-0.0033665632,0.002278855,0.0013315748,0.00082332668,0.0010298164,0.0014387658,-0.002464225,0.0034455435,0.00045358612,-0.00055267226,-0.0014558399,0.00098188706,0.002150426,0.0062254794,
0.001870945,-0.00074666778,-0.0033251289,0.00020071845,0.00017294088,0.0013494935,-0.00046852064,0.0011877676,0.00076423353,0.0022240842,-0.00050314885,-0.0018646432,0.002554545,0.0003816447,
0.00042869184,0.00035984655,0.0031836541,-0.00031713413,-0.00075393789,0.00043868223,0.00056314664,0.00088804631,-0.00015535114,0.0011312737,0.00050038674,0.00042482312,-0.0040218455,0.0016789426,
0.059864901,0.047416834,-0.019063172,-0.020037096,0.015211712,0.036681773,-0.011651576,-0.021652819,-0.0031401529,-0.0065468651,-0.03277316,0.033696946,0.021502925,-0.028024551,
0.053158619,0.04493804,-0.028941988,-0.023736882,-0.032994642,0.025119044,0.00047624737,0.040652876,0.016821287,4.1479839e-05,-0.032607294,0.053932828,0.13724824,0.027939173,
0.029545527,-0.013659257,0.10232992,0.067353592,-0.0069875002,-0.023739777,0.029271442,0.027865036,-0.010434605,0.023239972,0.0013021175,-0.0012538599,-0.022390445,-0.015529631,
-0.010902237,-0.011623205,0.027485922,0.021605931,-0.0085318367,-0.018076759,0.0014270116,-0.015395223,-0.006332406,0.0062242638,0.020716297,0.0028690895,-0.026230663,-0.01373607,
0.013842108,0.0084145213,-0.019589847,-0.032627625,0.083154363,0.026656782,0.00064313041,0.010629759,-0.0056315105,-0.0043783883,-0.017591674,-0.0024295451,0.036050116,0.0087013759,
0.03410081,0.046122154,-0.02460964,-0.070827788,0.0059018695,0.080625616,0.011680972,0.030591203,-0.011505539,-0.0036473301,-0.052490533,-0.014353561,-0.017208218,-0.042503366,
0.044592634,-0.057887851,-0.0077391363,0.017131979,0.0041528807,0.0021277194,0.055948024,0.037484278,-0.0054812778,-0.028961963,0.0087696422,-0.0053788908,-0.0010361163,-0.010164808,
-0.02521306,0.013049165,-0.020228974,0.02051222,0.01084671,-0.016495403,-0.0056617478,0.004472033,-0.0029527725,-0.0039933528,0.0016591632,-0.025437669,0.038267451,-0.011756886,
0.019085437,-0.056283135,-0.074686715,0.055647416,-0.0047688866,-0.01998095,-0.0078470989,0.034766501,0.0055078376,-0.0091703474,0.022142458,-0.039685631,0.093031441,-0.055144378,
0.026913954,-0.002101124,0.019270884,0.073430066,0.034122174,-0.023611097,0.016190822,0.032032576,0.00085564153,0.10443528,0.017700825,-0.037321999,0.0024251271,0.037844025,
-0.036460239,-0.00061720374,0.088776147,0.034031573,-0.037379475,-0.037548204,0.010727332,-0.007514494,0.00032899863,0.022153023,0.095953301,-0.038249845,-0.0089809822,-0.048134329,
0.025855265,0.041605337,-0.066797633,-0.038805663,0.00063681821,0.012047587,-0.0010858065,0.016233297,-0.0023353912,0.029577392,-0.057919704,0.042134062,0.016192216,-0.049300138,
-0.0094966627,0.016575395,-0.023902201,-0.013356859,-0.0040365142,-0.0082432855,-0.0072146582,-0.0071246423,-0.0084953179,-0.003600259,-0.0053773448,0.0059116572,0.03478946,-0.011540464,
-0.038028845,0.0032644993,-0.029287878,0.01480971,0.014877361,-0.015379664,0.0098007546,-0.0060396125,-0.0014714814,-0.012066893,-0.00086091646,-0.019913808,-0.034458573,0.081821385,
0.10447614,-0.027896955,0.0087861659,-0.17808896,0.0072957142,0.011028139,0.015070908,-0.06394667,-0.021863746,-0.043232014,0.027440569,-0.019627836,-0.11754964,-0.09156444,
-0.25237562,-0.049687373,-0.043945461,0.32343694,-0.16726966,-0.13238366,-0.07187051,0.028757614,-0.15224958,-0.14153426,0.066337029,0.087828984,-0.050650024,0.26127408,
-0.0080107868,0.00080252553,0.011655183,0.0084728268,0.0019945985,0.0019744339,-0.0022197236,0.0011784719,-0.00065404102,-0.0032290909,0.0017622404,0.0078274207,-0.00034832952,0.0064159677,
-0.37236994,-0.5998485,-0.34650622,0.035359648,-0.14200354,0.25639313,-0.28146881,-0.076137178,-0.0432217,-0.29647904,0.31347735,-0.58093299,0.65866336,0.051552122,
0.014096349,0.0060920936,0.016493711,0.023666733,-0.0046543435,-0.00029401497,-0.00052963777,0.020408984,0.0084029364,0.0082869218,0.0040877747,0.013260923,0.01779715,0.0001907846,
-0.0017593586,-0.0027322305,-0.011765911,0.010678974,0.0086884197,-0.015981151,0.0051979215,-0.0065279312,-0.0046270085,-0.0091370936,-0.00048982961,0.0025215577,-0.0099414138,-0.0041456121,
0.0042847586,-0.0060408351,0.0044568292,-0.0020332269,-0.0042419687,-0.00064319072,0.0011188062,-0.004544956,-0.0027167634,0.0046289458,8.5848265e-05,0.0039953882,-0.0072954405,-0.0062878194,
-0.047948526,0.14653036,-0.13973296,-0.18603987,-0.059768416,-0.061170834,-0.036197047,-0.04316194,0.031848377,0.030921253,-0.093857302,-0.046491217,0.038166754,0.13595427,
-0.090169705,-0.12831576,0.11699853,-0.23110108,0.11418941,-0.13139406,-0.00347691,-0.16934608,-0.024006334,-0.30386818,0.020949415,0.21546438,-0.057259387,0.063756001,
0.53658911,0.15771241,0.24283455,0.55663376,0.38068908,-0.24257025,0.10910175,0.35280772,-0.17591274,0.40697522,-0.13578454,-0.25741955,-0.43054185,-0.42073599,
-0.0004135224,0.079528494,-0.077201975,-0.051692982,0.078511095,0.018303813,-0.014379114,-0.050872005,-0.0017911572,-0.022101581,-0.022611084,-0.015522936,-0.010495534,-0.068679759,
0.09518291,0.0074190966,-0.26117426,0.0031036583,0.1023321,-0.053704593,-0.0076977526,0.059634032,-0.055736994,-0.047674352,-0.055962449,-0.071791408,0.25877449,-0.087410679,
0.0096880413,0.022130097,-0.0068094405,0.0013274673,0.069690464,-0.015243326,0.026402973,0.0021965087,0.0081482519,-0.006964982,-0.01989789,-0.019837679,-0.011227054,0.03537272,
0.011803186,0.019783148,-0.041999667,0.0092024085,-0.038835304,-0.0038742363,0.0043805887,0.040545668,-0.028331133,0.048875539,-0.0091562437,-0.010805151,-0.026812586,0.01454998,
0.026538087,0.0082443126,0.031071522,-0.076772434,0.022099748,-0.0060385158,0.017381425,0.0051796435,0.0051546288,0.0081981087,-0.0070251348,-0.032532413,0.0065020272,-0.091393652,
0.0074875267,-0.035971188,0.029334244,-0.034105327,0.063657075,0.073203178,0.018149984,-0.02650081,-0.022689588,-0.010833844,0.0068673129,-0.049736201,0.011208971,-0.10856429,
0.018197092,0.051778219,0.026461367,-0.086409972,-0.038675473,0.0038191861,0.003088819,-0.068663508,-0.0072765629,0.04315037,-0.048243782,0.095449751,-0.081982479,0.02690016,
0.00092031878,-0.0075727834,-0.02273543,-0.0312239,0.068094894,0.013835659,0.0065159322,-0.0072090092,0.011039588,-0.027567964,-0.025835122,-0.0047064241,-0.038798307,-0.010969692,
-0.0013827018,0.032123013,-0.074205686,-0.015462299,0.0072031782,-0.0060123511,-0.012215665,-0.090213369,-0.0034536492,0.001528255,-0.023953696,0.038420438,0.0030835938,-0.017812605,
-0.011412413,-0.058823419,0.041009527,0.0017873867,-0.056837408,0.015897507,-0.019327156,-0.0039058743,0.042632254,-0.047010099,0.030477052,0.033648219,0.042783841,0.081351782,
0.052894922,-0.086407926,-0.12272316,0.040861584,-0.1214677,0.029847066,0.040589071,0.015965759,-0.0048780543,0.014411498,-0.066306024,-0.11330179,0.029004236,0.06928532,
0.010610107,-0.018620344,0.034530437,0.077518344,-0.010731367,0.020341144,0.0040806754,-0.020647983,-0.015658466,0.010877386,0.036326981,0.0095253976,0.028153662,0.017941951,
-0.083748162,-0.031845921,0.019955392,0.0498276,0.073797395,0.045613096,-0.0058237181,-0.056157227,-0.02894408,-0.016906475,0.032869052,-0.069074003,0.049817306,-0.024103061,
0.048784731,-0.014294328,0.010686065,0.057555268,-0.069967488,-0.020237957,0.00037090331,-0.0013770203,9.753217e-05,0.080830493,0.07385539,0.014240615,-0.017321696,0.023276511,
-2.5004831e-05,-0.0029570489,-0.0045733637,0.00064678503,-0.0038084771,0.00084333644,-0.00052107739,0.00075582834,0.0011070433,-0.0011223526,0.00016641057,-0.0061491978,0.0053608667,0.0050571715,
0.0024027308,0.0021518317,0.0062138071,0.0044077992,-0.0072433597,-0.0015537818,0.00040542898,-0.0013428251,-0.0009565532,0.0042951744,0.0048907783,-0.00053449289,0.016286161,-0.0057173073,
0.00033752336,-0.0023717368,0.003733394,-0.00056542631,-0.0021123328,-0.0011892951,0.0020240391,-0.001642153,0.00016892518,-0.00037709936,-0.00028876788,0.0054690308,-0.0027960681,-0.0026610446,
0.00087158638,0.0005077484,-0.001680929,5.4552793e-05,0.003822689,0.00024327285,-2.7069829e-05,-0.0013849788,0.0010069778,-0.0013038102,-0.0020790867,-0.003045438,0.00069433007,-0.0009228574,
-0.0026892147,-0.0020707813,0.0026451379,0.0022560563,0.0011443517,-6.2688657e-05,-0.00091090396,-0.001903218,0.00097924023,-0.002248067,0.0020298844,0.0025086301,-0.0015138423,0.0015518592,
-0.0047422601,0.002309,-5.6535455e-05,0.0011233004,0.0017521478,0.0043564802,-0.0057777929,-0.0015696919,-0.00018478548,0.0027348301,-0.0015579302,0.0016068911,0.010867438,0.00053667163,
0.00088879287,-0.00014291787,0.0067801854,-0.0003050233,0.00051863299,-0.0013528125,0.00016296114,-0.0011101881,0.00047839039,0.00031988462,0.0018508404,0.0032534105,0.0024112337,-0.0030343379,
0.0020702214,-0.00025906343,-0.0014735751,0.0015829798,-0.0013364999,-0.00071530963,0.0012286557,0.0026545469,-3.0710882e-05,0.0016083095,-0.0014672432,0.0021857245,-0.00013494752,-0.00081944298,
-0.0015539434,0.00022875027,0.007762161,-0.0020410535,0.0016768901,0.0025954323,-2.4851254e-05,-0.0015791917,-0.0015088821,-0.0032600322,-0.0013979328,0.0095207199,0.00038159425,-0.0012118501,
-0.0055419775,-0.0022924301,-0.007343173,0.0051998079,-0.00055588324,-0.0035387546,0.002208327,-0.00050769258,-0.0017111315,0.00057364394,0.0040108953,-0.0048930707,-0.00047223622,0.0019398293,
0.0051843648,0.0091894756,0.0028053592,0.016547595,-0.00033059309,-0.0013271266,-0.00065594108,0.0031760232,0.00054025808,-0.00081462023,0.0016597452,0.00688476,0.011990482,0.00038530761,
-0.00011562792,-0.0012724623,0.0067324581,0.0019977067,-0.0049752622,0.0020029991,5.4889387e-06,-0.0019994832,0.0021905047,0.0028579379,-0.001998128,0.0042742694,-0.001488746,-0.001245615,
-0.0018106308,-0.0013634024,-0.0056263476,0.001275738,0.00080517887,-0.00076086727,-4.6566689e-05,-0.0017064741,-0.00010898274,-0.0018449596,0.0024521102,-0.00036417302,0.0042256897,0.00087080781,
0.0028098237,0.0011415318,0.0039772726,-0.00071115468,0.0021135168,-0.00021463209,-0.00032559898,0.0006203497,0.0016039182,-0.00061458787,-0.0028420874,0.0034223973,0.0013184608,0.00057792546,
0.016121573,0.064971159,0.09478816,-0.060155479,0.029567923,-0.01839051,0.007639269,-0.042250741,0.005172381,-0.023999949,-0.05209665,-0.0018886154,-0.073397245,0.0015640917,
0.0092650322,0.10963031,-0.056879424,0.025402701,0.022955447,0.010405763,-0.032134162,-0.02550327,-0.017343788,-0.01425761,-0.066582011,0.03696216,0.27275735,-0.013394654,
-0.027039251,-0.03710678,0.07276081,0.080377078,-0.054180058,0.028401041,-0.00010432195,0.0067609353,0.011598714,0.01537223,0.03822616,-0.00071925544,0.052844794,0.030842421,
-0.009609199,-0.025379064,0.00060712774,0.039612581,-0.025209077,0.0077095113,0.0021935328,0.011306989,-0.0082485542,0.024409461,0.0094110363,-0.0083396153,-0.045081987,0.0057022755,
-0.011889307,-0.04895186,-0.050516369,0.018790026,0.010635355,-0.0092515705,0.0096801711,0.0057939738,-0.014110465,0.00693749,0.019162651,-0.045514327,-0.037604745,0.0001946876,
0.034537342,0.037736916,0.0073620059,-0.080860679,0.029449935,0.012414327,0.020384484,0.017582781,-0.012226587,-0.0088968673,-0.021203385,0.037930673,-0.025555599,0.023342781,
-0.051944313,0.035521149,0.070993409,0.13535654,0.0049742961,0.057566307,0.058678267,-0.029330312,0.016672767,0.0017511612,-0.013288763,0.0023099007,0.030159594,0.023309347,
0.010231097,0.0068258021,-0.034867675,0.038739414,-0.051764257,0.004088785,-0.0063463681,0.011403575,0.0094472143,0.025328162,0.047078528,-0.049073249,0.031875683,0.015945099,
0.046238713,0.079717422,-0.033207212,0.05169381,0.0061403612,-0.032681449,0.024373599,-0.01780578,0.02070314,0.00033604289,-0.034782198,-0.016716152,0.048123644,0.0058693646,
-0.042698256,-0.052568692,-0.070203351,0.11650814,0.025560226,-0.017737695,0.0091957143,-0.0091281821,-0.0082953867,0.020728288,0.047572191,0.027401632,0.025242579,0.063881275,
-0.051170779,-0.019868328,0.0078575302,0.15976832,-0.025729645,0.011482324,0.021376043,-0.057106219,-0.050017837,-0.033753815,0.038665545,0.013462581,0.01467442,0.036678402,
-0.033202488,0.020949592,-0.060067635,-0.06721936,0.03592002,-0.015623505,-0.01472866,0.0079425597,-0.019725705,0.0067263489,-0.027117962,-0.015638826,-0.061292727,0.0041136457,
0.0035443574,-0.0043282478,-0.00075541154,-0.047026927,0.012781519,-0.018873437,-0.012534259,-0.0012808366,-0.0023284495,0.0020178485,0.023481778,-0.0076569516,0.030818823,-0.022765665,
0.012728449,0.034345494,0.050798212,-0.0435677,0.009760973,0.024791326,0.026202231,-0.011868443,-0.0011452124,0.0025349777,-0.022754526,0.0021423819,0.0040456789,0.023157851,
0.12476887,-0.031519478,-0.043287095,-0.32051455,-0.0059711117,0.0055292095,0.0057663148,-0.093566673,0.0041791724,-0.027324954,0.01888317,-0.098814783,-0.20083965,-0.071390594,
0.1488065,-0.2392481,-0.38094644,0.13000194,0.37102791,-0.24061969,0.19900009,-0.21489498,-0.070030095,-0.18674131,0.096066432,-0.21827867,0.01198683,0.18198075,
-0.0019829574,0.005321078,-0.0096700024,-0.0048003933,0.00051307126,-0.0024885938,-0.00076981982,0.0081594807,0.0024151761,-0.00060398449,0.0010393644,-0.010251571,-0.0055185975,0.010073311,
0.51919148,0.16021637,0.25148704,0.54122482,0.40508311,-0.23195781,0.11173054,0.35022664,-0.18679885,0.39899269,-0.1355595,-0.2673537,-0.43431759,-0.45739328,
-0.02324147,-0.0082517161,0.00080110608,-0.023567093,0.013104473,-0.0037173339,-0.0072079428,-0.0014554223,0.012720498,-0.0026050124,0.011637133,-0.014225915,-0.026577903,0.0055772624,
-0.0056277638,0.0083176429,0.0037026986,-0.00032507558,-0.016171257,-0.0063179558,-0.0055753047,-0.0033485401,0.00029876277,0.0045310197,-0.0048408296,0.0038674995,-0.0029038884,0.011358312,
0.0029734297,-0.001489717,-0.015268218,0.0041830803,-0.0019019087,-3.6464276e-05,0.0034814042,-0.0070495969,-0.0030390809,0.00068424435,-0.0024303483,-0.0063213965,0.0060823871,-0.0013497748,
0.068398276,-0.064441569,0.1065237,-0.068099218,-0.085102658,-0.092796047,0.0099649765,0.080658304,0.0089643207,0.0052597469,0.10343535,0.045653566,0.0025290668,0.14853119,
0.18569916,-0.099196958,0.021307767,0.26665054,-0.076047353,0.038547328,0.032962584,0.21155188,-0.10111751,0.033974392,-0.09523836,0.067577819,0.39375896,0.0041840038,
0.27714687,-0.18906481,-0.96104305,-0.54709637,-0.33163717,-0.16847932,0.11925146,0.62090114,-0.1804618,0.24200042,-0.014274534,0.26710403,0.48309538,0.11120053,
0.096626303,-0.016304776,0.012171068,-0.12002687,0.020211685,-0.043524867,-0.0072476076,0.04129537,-0.040709574,-0.096440614,0.01007567,-0.054191761,0.048568283,-0.080736086,
-0.098491672,0.10426122,0.063553501,0.00023533471,0.1334822,-0.094151049,0.050228746,-0.19105243,0.00099116896,-0.033787171,-0.039441098,-0.0098831037,-0.21635398,-0.031801928,
0.024778374,-0.016866824,0.032447027,-0.043371415,0.046211769,-0.0047171502,-0.025428554,-0.049996552,-0.0038626144,-0.013658901,0.0069691178,-0.026840485,-0.028402902,-0.06696251,
-0.071574451,-0.027606537,0.047062053,-0.021901788,-0.045353961,-0.00022647479,-0.0043741642,-0.023857474,0.014942424,0.008326786,0.030637184,0.052921825,-0.038689168,0.12056876,
0.043157355,0.027638223,0.018603527,-0.017911719,0.057010707,0.041458965,-0.0028895096,0.036399717,0.026766049,0.018370092,-0.03684404,-0.035794639,0.079834573,-0.081166335,
0.05739551,-0.032478019,0.0064621795,-0.057783567,0.064153694,0.013798772,0.020978573,0.038485798,-0.0054551957,-0.027650267,0.0015502199,0.011083735,0.0036159332,-0.070783608,
-0.062114257,-0.037042017,-0.055306924,-0.019649062,-0.026556828,-0.036154254,-0.0088543798,-0.076918438,-0.018064876,0.010401278,0.028957853,-0.040647224,-0.074846038,0.014838387,
0.0094370894,-0.025521289,0.0081118945,0.054134953,-0.040510187,0.0019884361,-0.0090283379,0.063393224,-0.022968626,0.028288744,-0.0086490837,-0.027652958,0.056042655,0.020944821,
-0.034799443,-0.053503537,0.084810839,-0.031345338,-0.072803756,0.038817512,0.053143778,-0.010010732,0.090605308,0.025384461,0.0091750103,0.091353344,-0.049598884,0.024962932,
-0.0050603901,0.023611012,-0.06820788,0.029420582,0.015046199,0.027084105,0.014605287,0.034387146,0.0033898057,0.1189991,-0.03365329,-0.055163491,-0.0022002259,-0.0029159254,
-0.097384424,-0.0430747,-0.02399487,-0.16834085,-0.050886751,0.017754287,0.030771412,-0.12744072,0.028776404,0.021747417,0.036360793,0.10928691,0.10491199,0.035764211,
-0.047871644,0.035508728,0.0010428318,-0.0054901384,0.022798742,0.023343591,0.013808877,-0.063319893,0.022124944,-0.013957878,-0.019795212,0.072772681,-0.0069925518,0.012182273,
-0.007655156,0.0075964834,0.012729079,-0.018079405,0.10123963,-0.0028193989,0.012088414,-0.023302411,2.6436478e-06,-0.0073251617,0.01227693,-0.03840561,-0.042941582,-0.022684246,
-0.029129301,-0.039127329,-0.05862561,0.093948525,-0.13441304,-0.00014962418,-0.010447383,-0.019891155,0.011515948,-0.019208149,-0.00033405642,0.077348201,0.0050911148,0.035716329,
-0.00088118916,0.0012748159,-0.001119647,-0.0018343121,0.0026175356,0.0011234746,-0.00089509845,-0.00084407246,-0.00099674943,0.0026130865,-0.00028853293,0.00097900018,-0.0013059303,0.00070411997,
-0.0043008615,-0.0040094244,0.00053508506,0.0010442198,0.0038630898,-0.00046536013,-0.0016631802,-0.0015478361,0.002688921,0.0025804479,0.0045580968,-0.0056483735,-0.0030360202,-0.003804653,
0.001813086,0.00041484085,-0.0022285464,-0.00019906173,0.00043424802,-0.0021074074,-0.00035276226,0.0019295861,-7.468663e-05,0.00021218811,-0.0019515995,-0.0045286532,0.00081181202,-0.00017553021,
0.003726635,-0.00071661455,0.0039759323,0.002245386,-0.0017488558,0.0015990539,0.0004594732,0.0046883195,-0.00013496774,0.0009548102,-0.00076091149,0.0021369305,0.0025944472,-0.00074491739,
-0.00072011372,0.0026748827,-0.0046130464,-0.003457923,0.0033717189,-0.0011122641,8.1202612e-05,0.00027637178,-0.00037222259,-0.00036040868,-0.00091983311,0.0018215947,-0.0050849724,0.0015994419,
0.0023617577,-0.0027978754,0.006463598,-0.0012446683,0.0031603128,-0.00038850877,-0.00099137695,0.00025425056,0.0015203649,-0.0014770655,0.0043920089,0.0062784552,0.0039559616,-0.00071467516,
-0.0060070246,0.0036021794,0.00061675997,-0.0010454484,-3.4030472e-05,0.00149826,-0.0012326447,-0.0023230158,-0.00022994191,-0.0019523005,-0.0036302038,-0.001408392,0.00016020333,-0.00098724937,
0.0013189805,-0.0042056416,-0.0025621064,-0.0027178749,0.00028097177,-0.0012888864,-0.00039586269,0.0012112464,-0.0021395886,-0.0023761045,0.00048389736,-0.0013127858,-0.00048450391,-0.00090241313,
-0.0053470809,0.0027522225,-0.00016370904,-0.0051252818,0.00039015313,-0.0032231401,0.00045052595,-0.0059014379,0.00063279524,0.00027031884,0.00039000791,0.0013361168,-0.0048688064,-0.0039860976,
-0.00051270452,0.0012313635,0.0028456236,0.005261755,-0.00047706047,-0.00021901107,0.00049957708,0.0020639507,0.00088587097,0.00058733706,-0.0011669669,0.00055470959,0.0022295498,0.0011418457,
-0.0057381544,-0.0019851809,-0.0043770145,-0.010449695,-0.00010410781,0.0040461396,-0.0010978236,0.0013801873,0.0029475194,-0.0019676497,0.00099127981,-0.001584757,-0.0075622372,0.00018760737,
0.0036506505,-0.0025266511,-0.007148623,-0.00064676273,0.00097344825,-0.00043409838,0.0010228209,0.002766623,-0.0016527291,0.0037360876,0.00018606506,-0.0034170216,-0.00087268585,0.00075103299,
-0.0028291874,-0.0011481174,0.00055328485,0.0031886369,-0.0024129309,-0.0010619851,0.00044660552,-0.00092128598,0.00128654,-0.00067314687,0.00016150189,0.0038107615,-0.00082140255,-0.00091044836,
-0.0023452233,-0.0015990835,-0.0024278103,-0.0051812447,-0.0010143142,0.00046810132,-0.0011248418,0.00032130033,-0.00059503879,0.0021081358,0.0012117414,-0.0016922146,-0.0042291999,0.0037677718,
-0.0019584866,-0.0024365554,-0.017318041,0.0099166046,-0.047835665,0.00031336383,0.020278491,0.042005608,-0.0010287431,0.0068548078,-0.0037488527,-0.0040596653,-0.030198669,-0.013212871,
0.015087415,-0.024264149,0.060901774,0.034568649,-0.01226069,-0.013357209,-0.0076484105,-0.04019388,0.00013339213,0.0042210019,0.071461668,-0.0062493942,0.077291104,-0.057212942,
-0.033749439,0.017175051,-0.032525741,-0.025290018,0.090856417,-0.029612885,-0.0073289054,-0.057866249,-0.00051745159,-0.044401017,0.021014233,-0.0088733074,-0.0042163027,0.0036921279,
-0.0085607953,-0.0043208752,0.011384045,-0.065719229,0.01758025,0.012464666,-0.004897284,-0.025030206,-0.014588256,-0.0008248817,0.0059242688,0.0035127627,-0.035467454,0.023878304,
0.0017182325,0.0070248514,0.015407085,-0.0058194184,0.020523138,-0.014983751,0.0036977302,-0.0085952959,-0.0046280935,-0.014474817,0.0026954025,-0.0015848274,0.0093003787,0.0047611438,
0.029354792,-0.055854482,-0.040400658,-0.015382276,-0.026342997,-0.051555832,-0.0019357091,0.061514662,-0.00048191421,0.005263879,0.069146276,0.00038086104,0.0018045978,0.051949872,
-0.066399987,0.047631881,-0.010864303,0.059675806,0.090592346,0.013529934,-0.00017216153,-0.042569524,0.019936883,-0.017976133,0.031736594,-0.056956416,0.018132933,-0.012188881,
0.015208057,-0.0077639066,-0.022417976,-0.013727901,0.0059006908,0.013618888,0.014368805,0.0060780601,-0.0062088613,-0.019450109,-0.0069883053,-0.023833937,0.014558358,-0.024299102,
-0.01029236,0.022018228,-0.016663551,0.086582965,-0.03346012,-0.044007219,0.039796362,-0.067485838,0.011748779,-0.022211382,-0.0054291223,0.0073095187,0.072941629,-0.081689067,
-0.015528833,0.066526416,0.025095433,0.058640367,0.0058544346,0.0057050192,0.0025998841,0.0098681763,0.0092894931,-0.074147378,-0.037388648,0.049638042,0.095723421,0.014823489,
-0.020466132,-0.0076263424,-0.072799919,0.0010034333,-0.096348467,0.016798146,0.0098923045,0.011065984,0.016362412,0.063326533,-0.042993737,0.037589524,0.013016208,-0.035052974,
-0.037731457,0.016451735,0.019952824,0.02511994,-0.02832575,0.032473104,-0.019504893,-0.027533701,-0.0030232932,-0.017829385,0.0022290788,-0.055570841,-0.01243542,0.039523195,
0.00034788773,0.02442179,0.010235018,-0.002057112,0.0058468871,-0.010528334,0.0021194802,-0.022463563,0.0088240353,-0.030421812,0.001050277,0.00017912123,-0.025464697,0.024439186,
-0.016494657,0.0085614951,0.014738853,0.056774694,0.019412579,0.02125018,0.0028339151,-0.012036048,0.011144144,0.024035925,0.001723365,-0.044829893,0.080508442,-0.050527011,
0.087399843,-0.032924452,-0.069419782,-0.079846467,-0.012071597,-0.040926243,0.059406265,-0.030074114,0.016229045,-0.0042680042,0.0036871381,-0.012616625,-0.14440799,-0.084324955,
0.37082256,0.037238702,-0.23738117,-0.080375069,0.055396805,-0.067676236,0.33662293,-0.099708399,-0.0045797272,0.18524933,-0.2389883,0.025767191,-0.3265001,0.053961416,
0.0050707557,0.0043652198,0.0074057381,-0.0050751408,-0.010761512,-0.0047364823,0.0017390833,0.0039318744,1.3999115e-05,0.0025636348,0.00019896503,0.0030155937,-0.023517617,-0.011112655,
0.28474063,-0.17557516,-0.94669261,-0.55049723,-0.30101486,-0.16254963,0.1119482,0.63888101,-0.18198079,0.23107501,-0.013859226,0.25326701,0.49237258,0.094768292,
-0.005078561,-0.013582155,-0.014268197,0.014340163,-0.0095136232,-0.0087630837,-0.0067919356,-0.0066745633,0.0032707357,-0.0045903379,-0.0015501123,-0.0047137672,0.029999116,-0.012012183,
-0.017396613,0.00094419571,-0.015460261,0.010105412,-0.011860546,-0.0051899374,-0.0042810848,-0.013311843,-0.0063043751,0.0061419409,0.0025962768,0.010787635,-0.0037421825,0.0093662517,
0.015632007,0.006803737,0.0055267171,0.010538339,-0.0072468088,0.0028009115,0.004813027,0.0023709772,-0.0014913448,0.013037469,-0.0028263502,-0.0023641275,0.004233551,0.0052183705,
0.21871059,-0.22564744,-0.48050632,-0.016742923,-0.053480945,-0.19177779,0.093639614,0.00088213979,-0.1438843,0.049543683,0.14530653,0.019015341,0.22040812,-0.17712827,
0.17847363,0.025161098,-0.044792005,0.26709957,0.1666967,0.019970598,0.1123492,0.017928488,0.015956257,0.059753582,0.0030550518,0.033136354,0.137925,0.029111155,
0.65434041,-0.25354078,-0.37853229,-0.49638831,0.53105883,-0.94793209,0.23539497,0.27899987,-0.010582442,0.15019664,-0.32292695,0.38188939,-0.36761668,-0.25593527,
-0.025888735,-0.0049754223,0.073934782,-0.018197259,-0.018813033,0.058009526,-0.012013545,0.059499138,0.007784977,0.063033445,-0.047518252,0.019134226,-0.0048173546,0.009049293,
-0.14552213,0.10356709,0.35329823,0.14964996,0.054410158,-0.089794936,-0.01444886,-0.052523968,0.024423373,-0.044895111,0.020543927,0.18319874,-0.11429804,-0.15740377,
0.03052146,-0.042674647,-0.13367698,-0.062561645,-0.017586993,-0.067547079,0.013093906,-0.081476177,-0.061043831,-0.015950444,0.0088027048,0.040387478,-0.070664403,-0.13049411,
-0.04895835,-0.0011089919,0.082240043,-0.0010075142,-0.025259818,0.014003625,-0.004537508,0.032009391,0.02067259,-0.02004653,0.017680413,0.030544954,-0.070097303,0.10036393,
0.041261052,0.00070430233,0.11342204,0.01867628,-0.020508221,0.011632395,0.015251541,0.015309418,-0.0058980894,0.011474683,0.0012520005,0.0078475166,-0.022306476,-0.10988144,
0.053300602,0.020244186,0.14805654,0.0038186118,0.071609,0.07991672,0.038079936,0.03147775,0.029326349,-0.028887582,-0.026255527,-0.070134604,0.0075607534,0.0073266616,
-0.050973155,-0.034212592,-0.035645848,-0.027459173,-0.013564979,-0.067814439,-0.031214705,-0.068465492,-0.012605103,-0.0044000342,0.039321037,0.052567154,-0.11667388,0.033406312,
0.023844886,-0.020787709,-0.01524805,-0.059043552,-0.0003008026,-0.0059283618,0.014789376,0.022791196,-0.01231113,0.018808574,-0.0044733527,0.0010525352,-0.024707703,-0.057352837,
0.0074280418,0.05204086,0.16930272,0.017805852,-0.064870401,0.05477662,-0.017854251,0.038461523,0.051771641,-0.065167395,-0.0040459679,0.1380532,0.0044808355,0.1193598,
-0.024977138,-0.059179566,-0.10468912,-0.044010875,0.083143554,-0.08799045,-0.037764851,-0.051998994,-0.037145288,-0.048334239,0.055372768,0.053842451,0.020501561,-0.1161754,
-0.084702871,-0.066828111,-0.036446438,-0.08280311,0.034714361,-0.070115503,-0.072876746,-0.056139706,-0.031737517,-0.033666744,0.12839656,0.12016964,0.027635206,0.098443324,
0.016302276,0.023169525,0.1552265,-0.038901764,-0.01578738,0.031391895,-0.035937851,-0.059534062,0.031563418,0.024860758,-0.0028302724,0.0034750337,0.013300346,-0.013463094,
0.0044215936,0.047015666,-0.033609472,-0.048564372,0.11933301,-0.064800862,-0.0021443166,-0.028813229,-0.029233553,-0.023257905,-0.022705018,0.034529136,-0.061120259,0.017449193,
-0.039020682,-0.018539324,0.038658367,-0.090696176,-0.061094337,0.014289785,-0.031098391,-0.013458949,-0.015982918,0.018375164,-0.045711918,0.13247482,-0.095419622,-0.060742387,
-0.0009701836,0.00026671033,0.0039064363,-0.00029635986,-0.0027339249,-0.0013647564,-0.0018592253,-0.00064417267,1.409073e-05,0.0014409392,0.00026531153,-0.00042764198,-0.00060677697,0.0017500604,
-0.0019376117,-0.0042412221,-0.0047583637,-0.0023515059,0.0014592112,-0.0030688997,0.00068416999,-0.0017648642,-0.0014953436,-0.0024870409,0.00057578619,-0.0043214159,-0.0035360731,-0.0082820084,
0.0026735447,0.00025661278,0.0029139904,0.0015805742,-0.0031072111,0.0010444644,0.00028693361,-0.0045507167,-0.00088756031,0.0022344606,0.0031915565,0.00021160582,-0.00048268208,0.00017625543,
0.0035291428,-0.0018564388,-0.0031282044,-0.0030337303,0.00030818923,0.00034533661,-0.00095410245,0.0063857619,0.00017202776,0.0016030475,-0.0021254517,-0.0036129264,0.00045463253,0.0025988249,
0.0040725011,0.0034134706,-0.0011623436,-0.0014711271,0.0043112406,-0.0023048394,-0.000707994,-0.0034017048,0.00075624251,-0.002023985,0.00046657985,0.00083509592,-0.00034311825,-0.00026712124,
0.004190238,0.00017199282,-0.0070112703,-0.00041186821,0.0042421585,-0.0017290002,0.0020370096,-0.0011762452,0.00085962555,-0.0028272784,-0.001193222,-0.003872127,0.0073267023,-0.0050916221,
-0.0060977651,0.00027714043,-0.001045245,-0.0034684591,0.0023147887,-0.0023889461,-3.2569774e-05,-0.0053737595,0.00079724571,-0.0012728083,0.0023141782,-0.00094979136,-0.0060812729,-0.0020506133,
0.0011238097,0.0018289541,0.0003402179,-0.0055404437,0.0011692896,-0.00034261558,0.001668428,-0.00076476581,-0.001377774,0.0029881868,0.00011592689,0.00029617715,-0.0067344166,0.00494262,
0.0013399857,0.0035484801,8.6317592e-05,-0.0098650929,0.0081601446,0.00091779565,-0.0009260824,-0.00095241845,-0.00096847945,0.0027839994,0.002406078,-0.0046753999,-0.006322866,0.0067310897,
-0.0034259056,-0.0012179043,-0.0086603994,0.0036017763,0.0040733368,-0.0032174811,0.00085889923,-0.0030076286,-0.0015003524,-0.0040425756,0.0031439196,0.00043520891,0.0042513467,-0.0030905112,
-0.0056381176,-0.0068530111,0.00055335535,-0.0058315013,0.0020705075,-0.0015482307,-0.0043059406,-0.0081504969,0.00025332802,-0.0054855713,0.0048652436,-0.0039239104,0.0034414712,0.0019338289,
0.0051744064,0.00269975,0.0029311522,-0.0028731889,-0.0016603138,-0.00098730146,0.001154026,-0.001936655,0.002934055,0.002126981,-0.00057452287,0.0017077239,-0.0027579884,0.0020193414,
-0.0030399899,-0.0014886144,-0.0022969884,0.0033216461,0.0034333847,-0.0017104346,0.00093917802,0.00015856989,-0.0024223068,0.00030355296,-0.00056699901,0.0041792401,-0.0030510632,-0.0005014977,
0.0010043884,0.00076000038,-0.0020110331,0.0039067995,-0.00097490651,0.0037207429,0.00067559227,0.00078855799,0.00083817808,0.0026217721,0.00053824414,-0.0054737869,0.0042660475,0.00042095824,
-0.03553402,-0.0059317788,-0.026530926,-0.063213858,-0.023825494,0.049350927,0.00018175935,0.094578409,-0.017403013,0.015520135,0.00030246247,-0.055550869,0.010324513,0.017190878,
0.013407576,0.010523534,-0.0043240634,0.10636328,0.023210615,-0.056230249,0.014662137,-0.025423364,-0.01069987,0.0234628,0.022780414,0.039353062,-0.080882169,-0.043246849,
-0.022727585,0.015236646,-0.020043779,-0.055069715,-0.019418562,0.0036089208,0.017781251,-0.020430978,0.00042594703,-0.0122329,-0.0020933447,-0.0019804904,-0.0082071773,-0.04297068,
0.019248712,0.011567457,0.0048964873,0.0069962774,-0.065841791,0.049454156,-0.0089318146,-0.0085520573,0.023784599,0.026519079,0.015110728,-0.031161616,0.095613496,0.022519912,
-0.009631834,0.0035907766,0.045972004,-0.038149989,-0.06432926,0.009215434,0.022795672,-0.054910698,-0.011197935,-0.043929954,0.0020152547,0.062516965,-0.05046547,-0.031116558,
0.057857349,-0.047472165,-0.02021294,0.044675059,-0.093559852,-0.018374165,0.032697965,0.042763167,0.0069309209,0.023878029,-0.029083035,-0.00027280745,0.13162337,-0.042864762,
-0.0011799142,0.057542132,-0.030272755,0.023482876,0.054671061,-0.08612128,-0.043668504,-0.0021487303,-0.024656348,0.019442272,-0.032564953,-0.042072871,-0.023987764,-0.06355192,
0.021629879,-0.010723285,0.0084079932,-0.011773356,0.017007924,0.034986768,-0.018137445,-0.034922317,-0.0057721596,0.033383036,0.019663767,-0.021852073,0.026733141,0.024855241,
0.020193486,-0.033861505,-0.034790876,-0.016452453,-0.052972984,0.0013994669,0.010363143,0.034524397,-0.035954356,-0.01692457,0.055832317,-0.047612488,-0.010106132,0.12365801,
0.025874198,0.051254061,-0.085640617,0.0095080472,0.080290205,-0.025861557,0.021206068,0.048619962,-0.035865004,-0.074845007,-0.0090576208,-0.037331291,-0.12723545,-0.031338474,
0.035679106,0.013003171,-0.084344322,-0.13408818,0.02173078,0.040283046,-0.058910019,-0.0075990247,0.0029155517,0.011504661,-0.067609454,0.037995781,0.046402485,0.017007732,
-0.068595337,0.013884735,0.1151984,-0.0064702871,0.040974222,0.0018016648,-0.011975725,-0.096788656,0.015800856,-0.083749418,0.050866433,0.05389226,-0.078549659,-0.00477245,
0.02338699,0.039938467,0.016675127,0.097018913,-0.0036366739,-0.017748441,0.033134322,0.011673914,0.020679897,-0.0042980024,-0.03180325,-0.0045477195,-0.0042062789,0.00015772531,
-0.06144825,-0.030257522,0.097166469,-0.053228426,-0.048654045,0.0022257226,-0.024235953,-0.045198185,0.0062835178,-0.022659547,0.022250576,0.030452446,0.0049462934,-0.055462449,
0.063476129,-0.029184941,-0.11868945,-0.1126043,0.10587258,-0.072562162,-0.040426204,0.0021948535,-0.00046342635,-0.033257833,0.057921405,0.053745356,0.027368546,-0.062463189,
0.26986405,0.49082094,0.047600558,0.57519021,-0.034001085,0.11605794,0.18895437,0.24908664,0.1631969,0.41780853,-0.23360714,-0.47330554,0.077795998,0.77075464,
-0.010707228,0.0051576221,-0.0028434499,-0.0034467127,0.0032862496,-0.001969389,-0.0037306359,0.0043770985,0.0006759994,-0.0013169181,-0.0046965768,0.0045157484,-0.011976101,0.0039953248,
0.66370447,-0.24618875,-0.31587308,-0.46632742,0.52843699,-0.89533646,0.23876914,0.29828361,0.0023673596,0.14691484,-0.33221318,0.3479902,-0.32640646,-0.25621285,
-0.0052159571,0.0046622631,0.0048650353,-0.010016603,0.012207685,0.0022922302,-0.00327511,0.00075032075,0.0033564098,0.0020774972,-0.0053101697,-0.00557998,0.00034514862,0.0031819982,
0.003681488,-0.0078049851,0.010661217,-0.015430868,-0.004771394,-0.00024061741,-0.004903339,0.0040482456,-0.00024741183,-0.0049847288,-0.0016595749,0.0045877414,-0.010807175,-0.013004279,
0.00079676681,0.004479286,0.00085008952,-0.0032210369,0.0071818745,0.0042445038,0.003455979,-0.00015165452,-0.0025649599,-0.0062086375,-0.0068805536,0.0018041262,0.0020136052,-0.0048404078,
-0.03162315,0.085367171,0.050032164,0.16607599,0.15297,-0.02764994,0.0011688249,-0.13112009,-0.028993296,0.0032485477,-0.033211517,0.10399145,-0.060417127,0.04351283,
-0.037797072,0.012401937,-0.14596405,-0.10853465,-0.056936631,-0.043374602,-0.037677437,0.045707117,0.000110347,-0.13316215,0.033798939,0.017031548,0.19233519,-0.012851075,
-0.24915659,0.10740085,0.37231468,0.19590516,0.30794416,0.31260554,-0.14149068,-0.58193968,0.083091412,-0.64593609,0.32050217,0.019918854,0.49865174,0.18262234,
0.037090083,-0.049689752,-0.043277175,-0.02546034,-0.004979369,0.011185121,0.03682,0.047571335,-0.0031216347,0.01823996,-0.037260792,-0.079413419,-0.055498085,-0.048020906,
0.077553967,-0.0059085549,-0.027863727,0.0045155913,-0.035466039,-0.04051132,-0.0065538951,0.16580902,0.023044107,-0.041298448,-0.0057432336,-0.030993971,0.077977169,-0.038850575,
-0.007959813,0.012012132,-0.049660631,-0.005978642,-0.00017253257,-0.0081344351,0.020733863,0.037119131,-0.034177922,0.013545812,-0.018790496,0.014239724,-0.052392634,0.00026771059,
0.012942136,-0.0040546401,0.083644351,-0.0057376915,-0.04874949,-2.4947648e-05,0.02774188,-0.037457427,-0.0019317881,-0.021980349,0.017176432,-0.023988227,-0.091708547,-0.0570313,
-0.006246885,-0.015706708,-0.020470638,0.068468504,-0.013523485,-0.0065029423,0.012599865,0.033428337,-0.01791316,0.020906564,-0.0032024355,0.0028527146,0.054454261,0.017339067,
-0.0091138507,-0.013484613,-0.011821789,0.023858432,0.015840514,0.010870818,0.0054414044,-0.045235991,0.017546138,0.002626283,0.003172339,-0.061797935,0.054443446,0.0068715463,
0.037512641,-0.038872632,0.012855546,-0.018535736,-0.037606644,0.0094570109,0.0062783098,0.051886846,-0.01907606,0.01521323,0.012184616,0.012926315,-0.015453014,0.044724484,
0.024325419,0.016939117,-0.052404459,0.020839701,0.0086941134,-0.0033602712,-0.0089968444,0.022797129,-0.0030854841,0.025443687,-0.0067327709,-0.013023254,0.02687599,-0.010126516,
0.058673025,0.019330988,0.079847388,0.11800409,0.0044343004,0.036074542,0.0060138721,-0.0084826285,0.041660547,-0.027167133,-0.0098720196,0.029011114,0.12835861,0.036156381,
-0.059862725,0.11518883,0.026666162,-0.046879301,0.081440392,0.015333382,-0.040924758,-0.02826512,-0.0145002,-0.040909519,0.0041126661,0.0095838751,-0.045428229,0.11064115,
0.046873512,0.035966269,0.066565849,0.0034585183,0.061060255,-0.035695024,0.0092275457,0.020013142,-0.04875591,-0.059671188,0.013555471,0.014307885,0.016860969,-0.0012382137,
-0.04389397,0.0038932772,0.044140869,0.031418127,0.0071206233,0.0049547935,-0.020609296,-0.072288152,0.028215774,-0.042899547,0.038424209,0.00048712084,0.026011004,0.029427864,
0.020459255,0.032368407,0.016720638,0.07539099,-0.0061774534,-0.010415791,0.02455478,0.042543667,0.00068975905,0.034546749,-0.0087187514,-0.05691691,-0.038092201,0.0042174389,
-0.038478271,-0.039996089,0.049266554,-0.00025834518,-0.0088288806,0.0013320042,-0.019758649,-0.029043018,0.03544787,-0.065040113,0.079259355,0.073430262,-0.011098322,0.065232952,
0.002131077,-0.00017596588,0.00067365719,0.0033459852,-0.0043832342,-9.4982981e-05,0.00021514409,-0.0035069342,0.0043603949,0.0015559692,0.0028248068,0.00042167511,0.004169194,0.0023039412,
0.00050617044,0.0039456008,0.00087660197,-0.0023115594,-0.0020715484,-0.00079540784,0.00098138191,0.00031011194,-0.00014801384,0.0014916609,-0.0023482135,0.0043498694,-0.00050573243,-0.0032867984,
-8.6330954e-05,-0.00079961673,-0.0011987682,-0.0046163126,0.00051934784,0.002892183,-4.4772392e-05,0.0013104307,-0.00059465701,-0.0015661489,-0.0004700679,-0.00065744274,-4.9194722e-05,-0.0042758777,
0.0021489832,0.0015511913,0.0016789427,0.0034966976,0.00013134219,-0.00043026059,-2.1383548e-05,-0.0010412213,0.0011295782,0.0010657243,0.0018963778,0.0041921781,0.00053638822,0.0016841489,
-0.0011510987,-0.0030675686,0.00099336148,-0.0037150953,0.0021911547,-0.00025657776,0.00023232644,-0.00025581776,-0.00039912587,-0.0023909565,0.001760099,0.00035462928,-0.0014340029,0.00053144914,
0.00022094461,0.00058559962,-0.0058855413,-0.00065745528,0.0022934786,0.00226767,-0.0013646795,0.0045737169,3.5401289e-05,0.0025068709,-0.0013108647,-0.0058511837,0.00069714164,0.0051340253,
0.0036660865,-0.0013956271,-0.00070411831,-0.0009199947,-0.0030794068,0.00078443102,0.00084375846,0.001745771,-0.0012413719,0.0010233639,0.00062071223,-0.0020784354,-0.00046165239,-0.0016870003,
0.00068201131,0.0012545133,0.00097806288,-0.00098231266,0.0020775208,0.00064714268,0.00057872562,-0.0010033178,-0.00026817643,-0.0011804727,-0.0011026912,0.0011828317,-0.0017508368,-0.00077219059,
0.0029338874,0.00027448867,-0.00021750275,-5.3894317e-05,0.001911572,-0.00050985811,0.0003579387,-0.0019762767,0.00049265588,-0.0015981795,0.0023607353,-0.00024445511,0.0035459717,0.00039698654,
-0.0016828705,-0.0020162557,-0.00070300114,-0.0040610661,0.00033588751,-0.0014202717,-0.0025571777,0.0018008486,-0.00033968648,0.0011109446,0.0060142444,-0.00031315519,-0.0025466666,0.0037923405,
-0.00032154112,-0.0029129843,-0.0016320588,-0.0025516899,0.0036012662,2.6936854e-05,0.00048005141,0.0038896048,-0.0013354113,-0.00076428127,0.00030694173,-0.0065564025,-0.0011821169,0.0018921671,
0.0022437328,0.0023654627,0.00066158975,-0.00099007626,0.0044800887,0.0033576627,-0.00094379158,-0.001332044,0.0014644451,-0.00076974545,-0.00093503239,0.0021509891,0.0022118385,0.0010529723,
-0.00017907515,-0.00094328486,-0.00040259793,0.0017436874,-0.00080061623,-0.00039062132,0.00064337525,-0.0019106635,0.00065332804,-0.0012035118,0.00098772961,0.0015201836,-0.0014944118,0.00019603624,
0.0024145786,-0.0013020442,0.00041725945,0.00042363116,0.00095429811,-0.0011496765,-0.00037530524,-0.0003128399,8.6291855e-05,-0.00075598145,0.00042307851,0.0018205637,0.0022757359,0.00017779649,
-0.008567798,-0.032465425,0.082337596,-0.0033176338,0.014852683,-0.026097699,-0.0091795846,-0.073358409,-0.014085463,-0.022718478,0.0261836,0.069129436,-0.02685116,-0.02301392,
-0.021059751,-0.060319491,0.060318121,-0.052188425,0.0011867388,-0.038170541,-0.033999496,-0.045180061,-0.0046449907,-0.034118063,0.07722311,0.054182378,-0.010110419,0.060183194,
0.03630087,-0.0048731558,-0.00048256873,0.039065486,0.011423938,0.0035586839,-5.2688e-05,0.027511089,-4.2974004e-05,0.026475523,-0.011263951,-0.05584566,0.035773289,-0.012456892,
0.016046723,-0.0039816548,0.014127723,0.0065576747,-0.010448403,-0.018247036,0.014015792,0.02514614,-0.011892249,-0.0074476697,-0.0082528557,-0.038609192,-0.040773227,-0.024662616,
0.0262141,-0.0018957807,-0.049659285,0.016951451,-0.00065154066,0.019282001,-0.0028488164,0.045092868,-0.0020548809,0.022390546,-0.018431284,-0.023941648,0.040859528,0.0066913597,
0.029959037,-0.036397124,-0.0073828239,0.0069754759,-0.01552438,0.014909499,0.0025324228,0.040599077,-0.022252476,0.016839817,-0.02290521,-0.0019653966,-0.019096315,-0.066635011,
-0.017848439,-0.017178219,-0.01655883,0.046411762,0.0013767762,0.029230336,0.002376733,-0.0088558731,-0.0032656693,0.014349565,0.012651057,-0.0080960862,0.068962145,-0.047405413,
0.003634456,0.0077402668,-0.019071951,0.0419365,-0.0060290923,-0.0097577594,0.014880823,-0.0069996988,-0.0069315778,-0.015626737,0.0053684396,-0.044680721,-0.027927167,-0.013446673,
0.011363061,0.008962685,0.039801309,0.040431697,0.011632272,0.021647328,-0.005970767,-0.027575702,-0.01231376,0.030281474,-0.0099207399,0.03836002,-0.023316758,-0.0048101439,
0.028988085,-0.02049854,-0.059175144,-0.025499277,0.021679617,-0.010624436,0.0052203089,0.036994735,0.0026423962,0.014734851,-0.017704731,-0.012128145,0.0003455509,0.0055245465,
0.027970745,-0.12743135,-0.089405204,-0.014446083,-0.02842098,-0.022785192,0.0097387243,-0.011556771,-0.012592515,-0.029054316,0.050567791,-0.044552759,0.012924928,0.031398812,
-0.0059498796,0.0075608599,0.02723918,-0.05353637,0.033122011,-0.014165321,0.017718394,-0.020047362,-0.0079226122,-0.0400105,0.0099619283,-0.0010260119,-0.017991956,-0.0031393645,
-0.0048446107,0.0089021474,0.00043969889,0.025744693,0.025793814,-0.010273603,0.0051111491,-0.014135211,-0.0073907221,-0.0088381854,-0.0043084157,-0.028107164,0.045206328,-0.0021933061,
-0.018741997,0.012630992,0.037443121,-0.022296201,-0.0079461138,0.017930199,-0.0057175323,-0.0091582228,0.0068513922,0.0071500052,-0.011246869,0.04147421,-0.0010355407,-0.00017685554,
0.025456333,-0.051063342,0.015279445,-0.006299305,0.04792934,0.00065904233,0.0064425187,0.017290219,-0.00493022,0.032222752,0.0083523826,0.03683568,0.036324817,0.0037474061,
-0.11222887,0.30564918,0.072781641,0.59288198,0.065071445,-0.23738928,0.13899291,0.26636545,0.020155739,-0.16783872,-0.22467605,0.23423342,0.1243633,-0.33957336,
-0.0061744181,-0.0072534191,0.0043088083,0.013903216,-0.0032278311,-0.0051031005,0.0044343266,-0.0078935753,0.0029172962,0.0012940703,0.0057059774,0.0067532223,-0.0018605618,0.0044945602,
-0.24528005,0.093910977,0.35795816,0.20244242,0.31452062,0.31551463,-0.1399301,-0.57155708,0.080531508,-0.63739948,0.3119708,0.0030182711,0.50134034,0.19851152,
0.00475528,-0.0030557712,-0.0071743747,0.017265152,-0.0038512443,-0.0046323272,0.0061662664,0.010469902,-0.0003739181,0.0054825263,0.0006222103,-0.0085890464,0.0047334348,-0.015723563,
-0.0065378312,-0.00060902845,0.00030215178,-0.016830402,0.0025679069,-0.005173808,-0.0024625516,0.00088528522,-0.0031405761,-0.0035332562,0.002370408,-0.0032653171,-0.011716417,0.0080039604,
-0.0014471656,0.0012880912,0.0001975689,-0.00061224735,-0.0030051064,-0.0015650746,0.00074614948,-0.0012185993,0.0012648132,0.001694587,0.0016350116,0.0010602695,-0.00011031766,0.0029160468,
-0.030637841,0.019800569,-0.051228824,-0.21799617,-0.020705621,-0.018947322,-0.031128783,-0.078696081,0.021887859,-0.014769471,0.043409368,0.010538014,-0.024389208,-0.030940755,
0.051320309,-0.062466548,0.084083542,-0.14044377,0.045403499,0.02092451,-0.048210376,-0.004145865,0.029264855,0.0037951831,-0.0107621,0.017241422,0.029201802,0.048745475,
-0.23503572,-0.16689028,-0.016227212,-0.5592361,-0.088309415,-0.13641665,0.10570425,-0.39629636,-0.092676893,-0.15480649,0.058390279,0.23656004,-0.71873703,-0.49713135,
0.0061468699,-0.059071845,-0.014497578,-0.052071937,0.010758452,-0.021211926,0.009801389,0.018537538,-0.0041640897,-0.0085174262,0.047707496,-0.012455407,-0.029500558,0.053606007,
-0.043314109,0.0089750908,0.10397186,0.061270952,-0.030772073,0.022579806,0.043003763,0.0048952643,0.018657864,0.036230468,-0.064975577,0.10085477,-0.081332316,0.035432554,
-0.021857639,-0.017332482,0.033239774,0.041114863,-0.00047133976,-0.029744636,0.014379893,-0.020126084,-0.01489009,0.0047410862,0.02572165,0.04078121,-0.024800591,0.018661633,
-0.0019622638,0.017259575,0.016251062,0.000774452,0.040896468,0.016020288,-0.0035646605,-0.018816454,0.0092483928,0.01578794,-0.011432069,0.018348254,0.019356553,0.015162168,
-0.059377736,-0.018951824,0.030291965,0.049811801,-0.03078533,-0.0063041658,-0.011430503,-0.028739452,-0.006394455,-0.0050061753,-0.0063714565,0.037154278,-0.0057194686,-0.030833077,
-0.029058759,-0.016300455,0.069908065,-0.025786168,0.016581939,0.0010304587,-0.01415616,-0.0095508743,0.0039342663,-0.014965147,-0.001023063,0.056633922,-0.0050938899,0.024269033,
0.035209217,-0.017366357,-0.071094792,-0.0094028401,0.026245024,-0.001661793,-0.014543487,0.037003344,-0.0072760778,0.031601185,-0.0063800677,-0.056962534,0.047880873,-0.019387825,
-0.014494579,0.018772866,0.008518617,0.014809332,0.00067482665,0.01285385,-0.0059578596,-0.020312918,0.002981609,-0.0067069384,0.003066136,-0.034363518,-0.0082731344,-0.012240461,
0.036552345,0.010919716,0.024808727,0.13094542,0.12224206,-0.015888938,0.02784393,-0.037566189,0.0016811173,-0.088075309,-0.0066000812,0.066073954,0.10641611,-0.095614101,
0.027737167,-0.023906751,-0.02543392,-0.00033526782,-0.063964201,0.014223979,-0.0036253853,0.035228416,-0.010939213,0.01154229,0.051655605,0.0081343245,-0.029759641,0.037973607,
-0.056657304,-0.0078222014,-0.0047952876,0.033257931,0.07832026,0.0013093942,-0.011905479,-0.11223098,-0.018648228,-0.020314374,-0.034485731,0.048132817,0.011858785,0.11003215,
-0.0077372902,-0.0082844789,0.035818944,0.043796746,0.011236145,-0.014172292,-0.00074533324,-0.019775626,0.0084718054,-0.0098209442,0.033479203,0.025473815,0.0026955642,0.036800782,
0.021138156,0.019791774,-0.0061966032,0.011434286,-0.035163196,0.010776061,0.0077658516,0.015574616,-0.0027387678,0.010887487,-0.022540647,-0.010344387,-0.02861388,-0.042312235,
0.046025102,-0.025705672,-0.0021613458,0.0043287124,-0.011307008,-0.031256616,0.0051260977,0.041781219,0.016834115,-0.0094310755,0.042724583,-0.0077621059,0.060604564,-0.018808536,
0.0024013339,-0.0021476585,0.00030856288,0.0066330866,0.00048178469,0.0014237884,0.00089474804,0.0017920722,-0.00033843549,-0.0009471495,-4.7315464e-05,0.00094807085,0.0033440742,-0.002316797,
0.0011462484,-0.0027522802,-0.0036702985,0.0008894975,0.00021836685,-0.00048175972,-0.00010063245,0.0024668902,0.0001128643,0.0015193764,-0.00092970584,-0.0017845874,-0.0020241195,-0.00040493061,
-0.003935914,0.00043808975,0.0014155374,-0.0016588996,-0.0018307414,-0.00054720075,-0.000200954,-0.002459525,-0.00087321991,0.00033814376,-9.1695634e-05,0.00097976153,-0.0032872764,0.0016201021,
0.0018679921,-0.0006057518,0.00025238716,0.00095995125,0.00015796977,0.00068411599,-0.00017316465,0.00067056586,0.00068531398,0.00042846335,0.00062068981,-0.001718381,0.002304288,-0.00052014445,
0.00025690762,0.00031452677,0.0035684874,-0.00030397089,-7.507897e-05,-0.00031889779,0.00023828467,-0.0024745314,4.6313748e-05,-0.0010314505,-0.000126852,0.0032988365,0.0018446872,-0.00090891903,
-5.4093819e-05,-0.00053348806,0.00634198,0.00092529496,0.00092517339,0.00013258348,8.8585173e-06,-0.0038870977,0.0012153615,-0.00014999409,0.0016124815,0.0059281848,-0.0006201442,-0.0025606158,
7.9875107e-05,-0.00037877074,-0.0003107948,0.0040165246,0.0014246379,-0.0006389527,1.2285448e-05,-0.0026304483,-0.0005018724,-0.0023237585,0.00048393803,-0.0015421491,0.0012142812,0.0025222816,
-0.0025630874,-0.00073388386,-0.0015154319,0.0019025587,-0.00219083,-0.0020330347,-0.00021427453,-0.0016974464,-0.00023644922,0.00017770817,0.00023703871,-0.0017032519,-0.00043763301,-0.00044676854,
0.00060485117,0.0027544792,0.00084150989,0.00105733,-0.0023812222,0.0020131993,0.00095038129,-0.001076002,-0.00056045591,-7.5428299e-06,-0.0015716031,0.0041635112,-0.0007909636,0.0018595654,
-0.0036058756,0.0011916423,0.0024193319,-0.0030676854,0.0045130098,-0.0014315296,-0.00059426112,-0.0038121438,-0.0014207533,-0.0013842223,-0.00097400984,0.0029909833,-0.003795972,0.0013243935,
0.0021953647,0.0022567791,-0.00012102475,0.0068351592,-0.0014556957,-0.0037874352,0.00073199988,0.0027129338,-7.8865403e-05,0.0029645748,0.0013663256,-5.6624139e-05,0.0010185704,-0.0027724004,
0.00040218145,0.00082592036,0.0024474601,0.0018838726,-0.0023267988,0.00043664518,-0.00017710646,-1.1470092e-05,0.00055326969,0.0022953437,0.00033777972,0.0008338784,-0.0017941207,0.0011598986,
-0.0018205824,-0.00072891947,0.0035939676,-0.0019786023,9.0338175e-05,0.00095775396,0.00048632019,0.00045537218,-0.00013290444,-0.00074106199,-0.00020952466,-0.0011956438,0.00035686885,-0.0019143766,
0.00090609738,0.00022049684,-0.0023945117,-0.0033022268,0.00038214473,0.00046364029,-0.00066111923,0.0018454999,-0.00014831308,0.0014379592,-0.00073289306,-0.0023324488,-0.0016403504,0.0015688509,
0.0064560744,0.0071211017,0.054387468,-0.011724852,-0.0054601084,0.034672902,-0.026069221,0.002500145,0.020862084,0.0047428615,0.0098825269,0.022236093,0.019031001,0.044737598,
-0.00069725729,-0.021416229,0.030335321,-0.054506385,0.0226507,0.0079746011,0.0031291298,0.010718682,-0.01610747,0.0045183938,0.021022751,0.029106605,-0.022853621,-0.0039469659,
0.019661973,0.0090570689,0.0055747036,0.022923426,-0.0098420948,0.0015933164,0.0043279917,0.028457526,0.0023668069,0.0051595802,-0.021996683,-0.0050947795,0.028958463,0.0022011989,
0.028873615,-0.00015041401,-0.029968027,-0.030001293,0.011771526,-0.007343854,0.0076669531,0.018923742,0.00095446867,0.014961038,-0.0084332057,-0.018244709,0.011452723,0.00038874124,
0.001160778,-0.015086496,-0.027044621,-0.0029967016,-0.042900499,-0.011783503,0.0048128339,0.017103625,-0.006330877,0.015160771,-0.0036667683,0.025370303,-0.051807149,0.0020146782,
-0.042055623,0.0014159869,-0.043593422,0.0023421014,-0.05906047,0.011029902,-0.017414686,-0.043318588,-0.0072679007,0.028436066,0.012288797,-0.014273362,-0.0091276888,-0.036964112,
-0.10165459,-0.0015016063,0.11923046,-0.029082265,0.017733814,-0.018306984,0.0050714468,-0.071144345,-0.021437625,-0.018894235,0.0069925085,0.12978225,-0.089274598,0.034962617,
0.0091983601,0.022539339,0.0145866,-0.015750572,0.031247961,0.014384761,-0.0079054455,-0.0018392399,0.005510167,0.0019109429,-0.0094478048,0.0032297371,-0.022703649,0.022576139,
-0.0028085929,-0.023508533,-0.017026256,0.0366845,-0.0003446117,-0.035316163,0.0036976342,0.042583115,-0.021095335,-0.010830785,-0.017707208,-0.038075818,-0.034114024,-0.0035253027,
-0.017188478,0.061204138,0.039839734,0.091524988,-0.024482947,0.0013093184,0.0047707323,0.0061817834,0.00076585019,-0.0038089072,-0.025941985,0.042850611,-0.0090496824,0.029775264,
-0.022015551,-0.003825524,-0.033616077,-0.0077080297,-0.0010465504,2.1982036e-05,-0.0079171184,-0.00023635359,0.0028531215,0.027859498,0.0043856434,-0.035922142,-0.017831938,-0.0010565766,
-0.00043849144,-0.008960381,-0.036956427,-0.0072942161,0.011715777,-0.0056324879,0.00029971259,-0.01779029,0.0019233306,-0.0088708503,-0.006398391,-0.01330569,-0.0023851543,-0.0048850493,
-0.017205336,0.0075392645,0.010883375,-0.034281797,0.012007912,-0.021153159,0.00013242131,-0.022230315,-0.0024370412,-0.016554503,-0.00507442,0.0078243162,-0.036788191,-0.027597751,
-0.015425716,0.014500042,0.0080678089,-0.00037631061,0.037445751,-0.01570783,0.011563321,-0.0080453219,-0.0090153682,-0.0096736446,-0.0089188292,0.0041661869,-0.039466867,0.014738898,
0.0046376927,-0.0025312545,-0.095503593,-0.043654345,-0.052791121,0.006804812,0.01014736,-0.00107435,-0.01538143,0.021462379,-0.030755871,-0.088595511,-0.046557771,-0.055807871,
-0.061459862,-0.10738214,0.055542262,0.37516447,0.095374426,0.0012339241,-0.031940744,0.25942225,-0.037748102,0.031223777,-0.0046985802,-0.19802808,0.27756583,0.37561234,
0.0028196663,-0.0004285339,0.0037112573,0.0036371964,0.0072175778,0.0059010596,-8.9486495e-05,0.0025906952,0.001148639,-0.0041580644,-0.0029180264,-0.0048226467,0.0090166267,0.0091949722,
-0.26306247,-0.17604843,0.013378742,-0.55529631,-0.093652324,-0.13402849,0.088491473,-0.41195898,-0.089618899,-0.15297522,0.06822872,0.26621996,-0.71347123,-0.47791991
};

static void stance_b(const double*o,double b[14]){
    double z[24];phase_b(o,z);
    for(int j=0;j<14;j++)b[j]=0.;
    for(int i=0;i<24;i++){
        const double *m=gain_b+i*52*14;
        if(!z[i])continue;
        for(int h=0;h<52;h++){
            double v=(h==51?1.:o[h])*z[i];
            for(int j=0;j<14;j++)b[j]+=v*(*m++);
        }
    }
}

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

static const double excursion[3][392][4]={
{{0.001772609043543,0.01246525086631,0.004999462522652,-0.01280322931298},
{0.02232146800273,-0.02169464843894,-0.03403629661405,0.04703480817317},
{0.003786582875828,0.00255203708734,-0.0030542859123,0.003417273879426},
{0.3345707954894,0.0599607075865,0.3511108688039,0.7206624089201},
{-0.03113069963209,0.004341830422436,0.6543537239101,-0.05404474299932},
{-0.006705903574132,-0.1382518708979,-0.04587810958997,0.0473680558548},
{-0.1565938407716,0.201849025725,0.2159748194983,-0.4617181186916},
{0.08389410952512,-0.07925969242732,-0.1658136175133,-0.003064217450191},
{0.2397588647283,-0.08963020619519,0.01691537407197,0.175749288709},
{-0.1040704556282,-0.01164493694532,-0.1665369068145,-0.02648453336904},
{0.2491136641823,-0.1585356368057,0.1848478851037,0.321808417631},
{-0.1516677177284,-0.115250949605,-0.2242922734123,0.4325777715581},
{-0.3863681954329,-0.1720880130307,-0.2896045439128,-0.1203782012628},
{-0.0005996254618142,-0.2289138092166,-0.04980835643599,0.03423323749101},
{0.2281316295199,0.05980271809104,0.3662359416857,-0.4690429339457},
{0.1713612210417,-0.6183896303852,-0.01071601653795,0.9388275753038},
{0.2617571010223,-0.2722904282146,-0.2569999851602,0.9277813892326},
{-0.1247916225296,0.1957611536254,-0.3080471744282,-0.3819243426227},
{0.1109637163925,-0.06656362156295,0.02558237735903,0.1046702056052},
{0.2113722514891,0.1065188599736,0.08611981889689,-0.09226574433467},
{-0.01081216380799,0.004687183877616,0.006765002253633,-0.01053064580605},
{0.006272617558581,0.002319419645059,0.01113377170174,-0.002018516012269},
{-0.001332880759298,0.005393693274618,0.002249523480895,-0.003002603202204},
{-0.001664282151523,-0.003397453245114,-0.004125290172611,0.006630037583424},
{0.001374819284422,0.001907547791222,0.001619521291676,-0.002786920332576},
{-0.0156946202517,0.0001257094320801,-0.01571633549243,-0.01565618370465},
{0.01470118902686,0.0006281367986284,0.01395536506477,0.01862683316955},
{0.0003524673036444,0.008057541814784,0.01114508291411,-0.01337900550464},
{-0.009944221177848,0.007105858313801,0.003086058719279,-0.01747331637578},
{0.003752555544578,-0.001744466486482,0.0002494980485994,0.0003717726160852},
{-0.003434263404628,-0.00491163769498,-0.01288136744816,0.00397252634661},
{-0.001423759600492,0.006169720205397,0.005263104002875,-0.00603369378716},
{0.002494270183356,-0.003148680842431,-0.003636152527714,0.005912310678179},
{0.0002544814505086,-0.009757513711246,-0.008036169967363,0.004850918096011},
{-0.01037619907869,0.1084179806453,0.2155277834078,-0.04839943385878},
{0.04589486389429,-0.01186115250703,0.007546302237786,-0.01464310704617},
{0.0176983822552,-0.08324165333911,-0.04821436712236,0.1331790815938},
{0.05408787160546,0.05423087338539,0.07690495881914,-0.004846620021966},
{0.02560756749863,-0.02889922033503,0.002735058246549,0.02147697765524},
{0.08410927218807,0.05554673368109,0.1716133578628,0.01828893655806},
{-0.02487874048706,-0.08298905376527,-0.1075857779305,0.1048802107684},
{0.006259727116363,0.1290820846608,0.2273299275634,-0.16617343022},
{-0.05233008183178,-0.1158601254229,-0.1014001560766,-0.02448819548224},
{0.07187210776279,-0.08116684086013,-0.08668209424017,0.2053424605501},
{0.03654272851865,-0.03354910567069,0.05993236406629,0.07397697683309},
{-0.01715057049923,0.01039803361491,0.05105691041662,-0.10565226533},
{-0.008138967240549,-0.02470396301158,-0.05698194083985,0.02645849350547},
{0.01695409208004,-0.0305069661654,-0.06498904562488,0.04602091273436},
{-0.005348539723583,-0.02430536139566,-0.08720831820083,0.00113245163459},
{0,0,0,0},
{0,0,0,0},
{-0.08973571399093,0.04522398421583,-0.07282252166837,-0.143617935812},
{0.08340985643655,0.04976498134044,0.1583853319305,-0.04898879422266},
{-0.06750762907592,-0.1037496872356,-0.1705772154379,0.03438884199711},
{0.01517773628421,0.0522446785662,0.09288496324703,-0.1089264825246},
{0.0404433972316,-0.1164911708534,-0.04905089235716,0.1844314178894},
{0.07477134061481,0.0201468394558,0.08400381194083,-0.07265230252521},
{0.0725335270647,-0.2561622995683,-0.3295200419093,0.3555353659573},
{-0.00974321770067,-0.1102474637912,-0.02098543236425,0.2981063278444},
{0.2443360790754,0.01857487312568,0.2298986966654,0.007703909627883},
{0.17181519843,-0.2480534350102,0.02743829742328,0.5249327291567},
{-0.05882407844413,0.03087874630606,-0.001963759693365,-0.1709034600209},
{-1.438083160943e-05,0.02812076295176,0.1732628564523,-0.1021147881809},
{-0.02240899386651,-0.05834580386705,-0.01839578937596,0.04289774794867},
{0.05568557580634,-0.06703039496335,-0.08018730078006,0.09560207120324},
{-0.04133678336295,0.02850367315953,-0.02604720503327,-0.05607296451893},
{0.1069327333192,-0.06781378224168,0.03198177837303,0.2334731165017},
{-0.003394517772498,0.01216212841676,0.004643806837933,0.005605204155372},
{1.182284009887,-0.2672029870799,2.45054492948,0.07692201397292},
{-0.5962440378894,1.178617809786,1.92717128015,-2.256062291462},
{-0.5584970125665,0.0242730877541,-1.534045016136,-1.573218887996},
{0.1676057734499,-0.05599831803378,0.09810664303828,0.4741936643645},
{0.2003520372995,0.3647008770646,0.2055863516265,-0.2541491068804},
{-0.02594372505667,0.1715904277868,0.3978010478129,-0.4454437778559},
{-0.1141431497754,-0.1875796455191,-0.2645656761784,0.1495541944789},
{0.1002544210072,-0.06600212432082,0.2128574682549,0.2032528894659},
{-0.1930246276131,0.007005075320101,-0.1888198426432,0.04373716873375},
{-0.136924389374,-0.1893901025973,-0.1941624459639,-0.04510010618132},
{-0.04917953992749,-0.3355926952801,-0.4247816495499,0.4953303042556},
{0.2357927223682,0.1822141935554,0.04656218140111,0.4041838293298},
{0.3740670181114,0.2507910851788,1.281478922141,0.1304607907103},
{-0.259539470076,-1.076140880508,-1.187074882845,0.2816581234856},
{0.1093715061825,-0.05105794060044,-0.1681289209142,0.359640076141},
{-0.08285229951623,0.1241111642645,0.02282155474258,-0.2876890824465},
{0.06792507088698,-0.07655102446758,-0.1861772126524,0.064317171011},
{-0.006240965273843,0.01348065717692,-0.01488383727527,-0.02880684738666},
{0.004371911872502,-0.01066247076145,-0.008361391796906,0.03016202180534},
{-0.01464380023951,0.01444059738071,0.005200442696169,-0.003106906332851},
{0.02312239608417,-0.008843060766617,0.01356152964892,0.01303536829474},
{0.001288308497187,0.01585398120283,0.009627476753194,-0.01935436231565},
{-0.02054302303413,0.01254336557596,0.01388588463813,-0.05635803890389},
{0.02262640719411,-0.02616344315428,0.01253313206914,0.05949509922377},
{0.01663035393472,0.01639985768286,0.01281560761381,0.006802948796566},
{-0.01782199906979,-0.02634329875482,-0.01644163110057,0.026549440544},
{-0.01169954347136,0.009589501878834,-0.02567595990365,-0.02128315517515},
{-0.000111860742098,0.03424030251285,0.04041513915826,-0.04280748091094},
{0.002316930471595,-0.02633503988472,-0.008985612554335,0.03015657606946},
{-0.01923551688275,0.01203880359293,-0.02080366517936,-0.03920613460959},
{-0.002014368703498,-0.02054425809548,-0.007818281029011,0.03463635620025},
{-0.2436872111489,-0.1026225815546,-0.3733325455116,-0.04237874135507},
{0.114342762665,0.1936595583582,0.3135994976859,0.0766488385887},
{-0.3106465104402,0.2088558818646,-0.06330446663692,-0.4770090333505},
{0.0003163571837472,-0.03211703135532,-0.007581043371865,0.01369435415819},
{0.1160320015163,0.2763043097394,0.2905978949141,-0.2289399274414},
{0.01088621908641,0.1245340048653,0.549176895611,-0.2139107115102},
{0.1302663386424,0.2508930351953,0.4323486505686,-0.1786322929705},
{-0.01673570500334,-0.1147498909829,-0.2377171271044,0.1182840998711},
{0.05067152827461,-0.2052917183049,0.02758299222793,0.7298671165119},
{0.1557157814804,0.01237732569084,0.3643608671636,-0.009609971290182},
{0.08941299634665,-0.2019101390338,0.1476707878064,0.1162308514746},
{0.2539665135007,-0.1533058780176,0.0902047342144,0.4374580613546},
{-0.1492081293811,0.01873737368124,-0.05790199841897,-0.1441612093428},
{-0.1545642629828,-0.1428619334398,-0.3326260633588,0.1032699768083},
{-0.01479048177557,-0.02907730740263,-0.07543791191116,0.03498334145889},
{0,0,0,0},
{0,0,0,0},
{-0.1734397192002,-0.02608164532462,-0.1693611101194,-0.04956160348742},
{0.1137618797381,0.1241717551658,0.2215317801097,0.04153927476125},
{-0.2077310419439,0.1049136830006,-0.06757292139243,-0.267347047986},
{0.02905026899767,0.00649924869131,0.03570243965204,0.006970590089274},
{0.091532261885,0.1751286797379,0.1999774147511,-0.1462843047424},
{0.03883557381206,0.1067376285889,0.443394100305,-0.1410127597794},
{0.07980584749651,0.1400207233082,0.255111741132,-0.08182420280955},
{-0.008340561492662,-0.01635590187608,-0.0528759457854,0.001166154141661},
{0.005075056688414,-0.2086540931095,-0.0390668182867,0.4914665960876},
{0.1530295773617,-0.04428426180039,0.1924884248314,0.1268541983249},
{0.09293591470213,-0.1637258646454,0.1530932922569,0.1457537909513},
{0.1663146306472,-0.1003706154806,0.09014123271752,0.2450997490055},
{-0.1055888862208,0.0003189444553834,-0.0680494677652,-0.08475255523265},
{-0.09643663787694,-0.1139543996323,-0.2620739406429,0.09525613617906},
{0.1250098424864,0.07722006822022,0.2985576631282,-0.04548199893275},
{-0.0815335145586,-0.2393472963925,-0.5428495821339,0.216234746404},
{-0.002838169798242,-0.00754104687954,-0.02545611091967,0.07390091926782},
{1.822151637515,0.2896627664422,0.8361839927603,3.219084464489},
{0.2303310408662,-1.732574975046,-1.214879592333,2.848138276541},
{2.291497836932,-1.041508566158,11.69728425567,4.603572411964},
{0.4000718459867,-0.2032334600732,-0.2065268124667,1.106152767317},
{0.4091340488856,0.2753710335097,0.8470058826724,0.4462320206017},
{-0.06301177820034,0.2965565010342,0.9172517555881,-0.1831685173083},
{0.4296241747558,0.01159485150484,0.1746936825767,0.6631896550761},
{-0.2345013410736,0.1915332247799,0.4509944585401,-0.7491217995696},
{-0.1611549108524,0.01122789109439,-0.159872439616,-0.3538683495428},
{0.6619087961802,0.1617988207555,0.5094130813303,0.5386254991342},
{0.3751887576786,0.3310741642788,0.3433315471853,-0.1604911098133},
{-0.9038349456185,-0.4269467771001,0.5635090258608,0.1853728389151},
{-0.6631704692944,0.1651492643617,-1.194582294885,-1.445435228555},
{-0.4658998049731,1.333279846221,0.4662976665465,-1.61135052145},
{-0.280955664024,-0.6034047220007,-0.8011968501206,0.8826523890552},
{-0.2435681046722,-0.007932061893036,-0.9469568541059,-0.4461919591411},
{-0.2896574599495,-0.1122037330549,-0.03869127776711,0.2019433577858},
{-0.03635496153726,-0.04701053409768,-0.04802871232956,0.07642525749464},
{0.0384409632291,-0.04189082525003,-0.0219297660332,0.08367412859118},
{0.02002969423333,-0.05870541713654,-0.08859880019981,0.04650478162267},
{-0.04080512505208,0.01339424665838,0.03278377076692,-0.04683851440806},
{0.02914240302866,0.01274067543293,0.01595647382852,0.02526004493654},
{0.05153019141879,0.003705667029929,0.007766428436394,0.1010187156847},
{0.06241610065689,0.02099629291933,0.07457762860532,0.07233374550435},
{-0.004736725662878,0.02713195554377,0.04504910393455,-0.06640908889071},
{-0.007866160422346,0.01247813015856,-0.02335389034093,-0.01739215567897},
{0.06027034830084,0.002899025078155,0.07617740543027,0.01196904484333},
{0.04029943160091,-0.003997150233473,-0.02595209465821,0.06538175413905},
{-0.0003228809484854,0.1082059878575,0.1349442917285,-0.09621072348385},
{0.01740208337518,-0.02042921897578,-0.002045618593439,0.03462820242808},
{-0.06760641905152,-0.00887590890478,-0.1071179911909,-0.05181869974177},
{0.06131028355146,0.03777757985226,-0.0601105611652,0.2154671273825},
{-0.1352909378366,-0.1530683555469,0.1486033468623,-0.3396093562011},
{0.06806102987815,-0.446345084624,-0.8056055079515,0.7865198635301},
{0.1867970702613,0.006753085593102,0.2567619434245,0.2563177566763},
{-0.06006714409964,-0.1980427388249,-0.1687572276673,-0.110875161573},
{0.4583051306968,-0.2941522587251,-0.192744528436,0.399426924959},
{-0.3059179538953,-0.02595638560692,-0.8258241631944,-0.2762272529356},
{-0.1008911092171,0.2244698963126,0.2333867741369,-0.1734412050302},
{0.2957824638424,-0.1087852862056,0.03506911446966,-0.02068387513056},
{-0.4799687502775,-0.08625706814344,-0.9458046656923,0.2557790552999},
{-0.2820489997313,0.3173570384966,0.9130368800017,-0.4005430313381},
{-0.08221199893177,0.1674915389282,0.714690326946,-0.4546653457046},
{-0.07446138034927,0.01178341177865,0.07098348855196,-0.08244999499577},
{-0.04101252797443,0.2863637578189,0.3294099779039,-0.5515326010644},
{0.0009543444855431,0.01857223725272,0.3986374314598,0.01814029957904},
{0,0,0,0},
{0,0,0,0},
{0.01658630482343,0.02686873740535,-0.08620761188302,0.1736905252475},
{-0.06291929781148,-0.07321797148107,0.2241613425267,-0.2671416415478},
{-0.004552750512509,-0.3515668845798,-0.712479887658,0.5944894917462},
{0.1733863863508,0.008832926839662,0.2363380262989,0.2224351691536},
{-0.0245932056494,-0.1168834262495,-0.0852560308043,-0.1344977900941},
{0.3970036797795,-0.232742990047,-0.08992174315608,0.3166976092624},
{-0.2475879292668,0.002531879222684,-0.6613535386806,-0.2507428140501},
{-0.08677057176571,0.1822033333523,0.178293402379,-0.1443482318109},
{0.2574849959886,-0.1719663936709,0.01570621296944,0.1657640446612},
{-0.3445634417419,-0.08773397047314,-0.718196135641,0.2585540334222},
{-0.1846901465853,0.1738643302906,0.85836138027,-0.2543779536076},
{0.001828820833431,0.0996987074209,0.6502633708605,-0.2825050428561},
{-0.1129489527668,0.009823843263939,0.02481263134004,-0.1092690367314},
{-0.0735796473367,0.19789098042,0.175084892073,-0.4309716348713},
{-4.405918675782,-7.505373393812,-12.35562001027,-14.78193471975},
{0.7043637848623,-2.291113994225,-0.2619250650491,1.99225115283},
{-0.7215667011945,0.5999054476093,0.6512009497593,0.04745670991403},
{10.64866513028,12.32826002896,14.33567552639,1.958668110209},
{5.086186521187,3.432780139517,10.00154365254,9.247684730657},
{0.3345707954915,0.05996070758735,0.3511108688071,0.7206624089237},
{0,0,0,0},
{-2.205993754783,1.810246928005,0.1430705568343,-8.384311356735},
{-0.3272766249402,0.5138524671105,-0.1600986124598,-0.8133578385496},
{0.7958987207906,0.07360813152095,0.6132616495396,-0.7334627456299},
{-4.122457588824,0.2025215166758,4.995895447848,-9.697396441568},
{-2.425408419777,-0.7380490949893,-4.603556097726,-2.388782009754},
{0.4446459468048,-0.1387641002084,0.9248367616061,-0.1508035495022},
{0,0,0,0},
{-0.003154437817798,-0.04441568210788,-0.03231389821022,0.06130879531435},
{-0.01075019964608,-0.0880587859887,-0.03818037237602,0.05518629880763},
{0.008487003830948,-0.04063204173751,-0.06705973809056,0.06802747278237},
{0.09056958383003,0.03519903333231,-0.3107671469098,0.2413998842481},
{0.5055729656424,0.1337024089449,0.9900588781463,0.7683629185251},
{0.02232146800257,-0.02169464843909,-0.03403629661438,0.04703480817315},
{0,0,0,0},
{2.13791705568,0.04747113626039,-2.082808526604,2.644164872566},
{-0.7098320332894,0.01901597685024,-0.3260317057252,-0.7977659325916},
{0.2655254407967,-0.1372229067753,-0.4605286879878,0.1464277030979},
{-4.890777827745,-1.211532403177,-5.962514966322,-5.140270465313},
{-2.125705188006,3.188609675081,4.9372529058,-6.353256546301},
{-0.03113069963378,0.00434183042003,0.654353723908,-0.05404474299823},
{0,0,0,0},
{-2.05601274153,-1.713228913013,-4.65435388231,1.911721262817},
{0.06020744385691,-0.01871259607511,0.2987142404009,0.2432613723092},
{0.1258452459776,0.2777595874922,-0.06055368068449,-0.1866950577216},
{-2.425408419764,-0.7380490949795,-4.603556097721,-2.388782009768},
{-1.459355890623,1.632516155511,2.066516097074,-4.923494725806},
{-0.03106974075713,-0.06927693598748,0.4083765150592,0.03801592953479},
{0,0,0,0},
{-0.01283501893718,-0.0001609848427627,-0.005935699367277,0.01010090318645},
{-0.05799183038677,0.00367131095873,-0.06020616731155,-0.08692282936316},
{0.003318080195899,-0.04416906555924,-0.02528718163887,0.033546311575},
{-0.1141303052135,-0.000386118637692,0.1954648994279,-0.1525366594275},
{0.1067284295102,0.002183521032523,0.1378792183879,0.4827979774074},
{0.001772609043605,0.01246525086623,0.004999462522597,-0.01280322931283},
{0,0,0,0},
{0.0004611697797481,-5.965861078574e-05,0.0004977052589677,-0.0002824829944778},
{0.05608197291996,-0.0448014606119,0.01086317597847,0.096786705003},
{0.004300818135065,0.0006359271235705,-0.008347392609061,-0.006313872694066},
{0.0878348654231,-0.07765940320844,0.01140248042944,0.3325508559341},
{-0.2114044255621,0.1333884931716,-0.05700297218125,-0.3732310009473},
{0.003786582875849,0.002552037087333,-0.003054285912266,0.003417273879445},
{0,0,0,0},
{-0.291347515312,0.09856090025614,0.5075750976149,-0.7442511802535},
{0.4513421722415,-0.1572316716928,0.1362416117138,0.5704639753012},
{0.197838162344,-0.2381781234568,-0.3168057468511,0.8574945657682},
{1.537344042752,4.44831162859,5.106527376522,-1.377123282275},
{-0.9888927413587,2.112599021161,1.082518710162,-4.878119201283},
{0.4402858629153,-0.3066581371474,0.3161659551636,0.599465257777},
{0,0,0,0},
{0.02455134873502,1.374158327147,1.129564281225,-1.347168069538},
{0.0002220584978051,0.3162988381184,0.4435220138946,-0.3603564804064},
{-0.2851270555502,0.06065209326197,-0.2505035741913,-0.8441952649033},
{-2.030982488494,0.8281342536919,0.8682564944038,-2.610033453236},
{-0.4184601378145,-0.4918442090162,-1.779349043529,1.067802514767},
{-0.2656437404531,0.07527884768743,-0.2230286457011,-0.1692176131486},
{0,0,0,0},
{-0.3000754071392,-0.6508458946548,-1.056150355637,0.2658861796125},
{0.1275865690031,0.01504601749804,-0.07843791716909,0.1041560446992},
{-0.2711664945692,-0.07486945147635,-0.4646805066553,-0.1170314681174},
{-1.251695392443,-0.1787925584538,-1.611891025946,0.7480824637243},
{-0.1523817361257,-1.494290859864,0.3917887160544,2.230767072397},
{0.1181625059429,-0.2376495387979,0.1353444832282,0.3988583134579},
{0,0,0,0},
{0.0007871753740912,-0.0002621453092291,-0.001751494333118,0.0009616930655998},
{-0.01496651618548,0.01255769485155,0.007123712809904,-0.04290795172598},
{0.01877243916751,-0.02752008968942,0.004873129217458,0.04331706485215},
{-0.03616221679379,0.03619036219908,0.06463671963789,-0.1188349941655},
{0.004561242001791,0.03558498726637,-0.03422534972902,0.003159093492296},
{-5.049628789311e-06,-0.0005165972674188,-0.003753714718527,0.003706353847287},
{0,0,0,0},
{1.514153692744e-06,-0.0002836849022993,6.599296100824e-05,-0.001409565087906},
{-0.0007509938801403,0.002484471926729,-0.004740503639878,-0.009016906292255},
{0.007189561694193,0.01685293126122,0.01105965550004,-0.008985730976122},
{-0.02069522118414,-0.06244636157221,-0.1386307561452,0.05478817345527},
{0.01283601843222,-0.0735733302456,-0.07042110946884,0.05087898571074},
{-0.006259151718822,0.0003060992054302,7.466052096546e-05,-0.0002285913108264},
{0,0,0,0},
{-0.0009831241536872,-0.0006714504777752,-0.001142298950586,1.451243012267e-05},
{7.66522942994e-05,-0.01291727329001,-0.01225704464429,0.005069903757276},
{0.0103868748488,-0.02759585576632,-0.01740627716643,0.01705967332843},
{-0.0004831383305269,-0.05510200212183,-0.01265642031348,-0.02619570358078},
{0.01268931482779,0.03672538150448,0.01845152613488,0.004187765335241},
{0.001330175287565,0.01487610019236,0.01231025647499,-0.009613103100861},
{0,0,0,0},
{0.01319203529463,0.04273688620843,0.1827795361774,-0.12681138024},
{0.1118198386705,0.09068674254021,0.2436284411579,0.0650955160456},
{0.1135003118719,-0.05575218848563,0.360546815797,0.07858080356507},
{0.06085002302507,1.8739922232,1.79788695236,-1.752204938299},
{-0.4513975172171,-0.3004045654507,-1.158531083466,-0.7117097990388},
{-0.0917064772764,-0.1735667369702,-0.4326332691794,0.1651090289989},
{0,0,0,0},
{-0.05122365552426,0.05408761942786,0.07731895831908,-0.01484863614568},
{-0.03253862219411,-0.2329837950111,-0.3083250996123,0.3145646397952},
{0.04626758644884,-0.0001357508662149,0.1925593857156,-0.04663000758402},
{0.6307531401108,-0.5830208213149,0.1864047720774,1.493070999332},
{-0.2165071196554,0.5800026051969,0.1050933414712,-0.9844003009649},
{0.05503617557964,0.159751921797,0.1491683649048,-0.2086287874594},
{0,0,0,0},
{0.06638046561238,0.008646321960216,-0.0365911644527,-0.002560410978535},
{0.04058352020262,-0.1357616053911,-0.1453153796316,0.1337317596364},
{-0.1532403774804,0.08511601642129,0.03881262884169,-0.4228173492706},
{0.5152531986264,0.6135862236928,0.7138876284096,-0.1866342567221},
{0.04597964365814,0.5131176035523,0.5476614938342,-0.838821336829},
{-0.00156241526819,-0.0577009409916,0.01032287498046,0.09836340718771},
{0,0,0,0},
{0.08675547617368,-0.1085927182488,0.02113097969511,0.001872749975979},
{-0.006124481825881,0.09011618820909,0.2192911191652,-0.1953872047489},
{-0.1577216418526,0.2744356066407,-0.03021053470578,-0.5950289390589},
{-1.413461965558,0.5298696953996,0.02136036829065,-2.09193090814},
{0.0307346267086,0.6721323111054,0.1430039612892,-0.5359197383007},
{0.04305858643834,-0.1237570577026,-0.1221602596242,0.2977786150241},
{0,0,0,0},
{-0.1334272268602,0.1091655776055,0.01330734556,-0.216808061999},
{-0.04525059648206,0.06022663909954,0.002195067495099,0.006668100414662},
{-0.1837557112221,-0.2464877616485,-0.4920938413071,-0.00640290759137},
{-0.03018921085362,-0.1742670842638,-0.293530508351,0.08402968194018},
{0.2515374098011,-0.6491378338539,-0.7246107546286,1.11287478695},
{0.08557612330986,0.113189618977,0.1968507510884,-0.05026209038776},
{0,0,0,0},
{0.03364770721225,-0.05908986564817,-0.03289363476854,0.08457384589703},
{-0.06619972088217,-0.01713770382763,0.008875045193761,-0.03095151542132},
{-0.006016475437218,0.03428933131604,-0.2148001526811,-0.011246905262},
{-0.03973909211473,-0.2406564637022,-0.1988314634193,-0.2794758886857},
{0.1167683925959,-0.2639117940801,-0.3742715939017,0.4964040595921},
{0.01100999540522,-0.004958131780309,0.0450322290839,-0.01164472854895},
{0,0,0,0},
{0.002094952565312,0.1397697757622,-0.03922070421546,-0.02343416305796},
{-0.063194174165,-0.049914980845,-0.05032647465707,-0.06398056668723},
{-0.06801558378649,-0.03228490433088,-0.04253491805334,0.01307309668254},
{-0.7864700080659,0.09860530056312,-0.4789530294928,-0.9717589048688},
{0.1384434841475,-0.1504759672938,0.1974646284658,0.8653112930694},
{0.0074845986866,-0.02588794654851,-0.03945213378691,0.02776781256336},
{0,0,0,0},
{-0.02408022074364,0.005343920043265,-0.01223142597584,-0.02926809226692},
{0.01588650521668,-0.01744478130614,-0.06604307847555,0.02218771317696},
{0.01670987581411,0.06139001266242,0.02274056803791,0.06810635064667},
{-0.006605996019575,-0.06854556599414,0.03242851019549,0.4020787042403},
{-0.2530247689889,0.08829319541593,0.5479084670567,-0.1848915742919},
{-0.003326088049577,-0.005193165867849,0.01917828979185,-0.01539069122023},
{0,0,0,0},
{-0.02721331938969,-0.01846474681871,-0.01751341896702,0.01378987276483},
{-0.05566407112172,-0.0441848854393,-0.04138492461017,-0.0454848195037},
{-0.0272133193897,-0.01846474681873,-0.01751341896703,0.01378987276481},
{-0.3272766249402,0.5138524671108,-0.1600986124601,-0.8133578385498},
{0.06020744385744,-0.0187125960747,0.2987142404022,0.2432613723085},
{0.006473975566087,-0.0257241223482,-0.03641733594529,0.03447213948875},
{0,0,0,0},
{0.0002888814999446,-0.0006905268806848,-0.0002115813284041,0.00084432622505},
{-0.006226665822483,0.007401732192998,0.01714934820421,-0.017929531306},
{0.01277209798671,-0.01754739600512,-0.01371693375155,0.02864168489197},
{-0.0129390709928,-0.08561349593361,-0.06380267692345,0.1311329707678},
{-0.09170003770693,0.0528673944414,-0.05987269857141,-0.1477854063424},
{-0.0008431268867282,0.003532557346886,0.002268700514868,-0.002735063273295},
{0,0,0,0},
{-0.0002789328301959,0.0008942863749379,0.0007335079237961,-0.001590111383562},
{-0.006202081467666,-0.004991814148566,-0.003681189269145,-0.001634686984193},
{0.007293410557583,0.001092057545886,0.004349605056561,0.00225473773375},
{0.04061585590965,0.08471703665356,0.032182369648,-0.02749790923581},
{-0.009584993244921,0.02116775934983,0.0352924740436,-0.09051768343404},
{0.0003364046622506,-0.001962742594936,-0.002323074223835,0.003755564308169},
{0,0,0,0},
{-0.02229256521863,0.03042954493257,0.02348043827473,-0.06436764600938},
{-0.1169134542448,-0.06699921736214,-0.2305044736983,0.04805387847277},
{-0.06030157170384,0.000678229227919,-0.0352908315812,-0.04977406196092},
{-0.1004064448808,-0.3033284256372,-0.1542630750444,0.2618041399905},
{0.5191930845667,0.1134743052481,0.2354750082442,-0.6475596657745},
{0.01177974444795,0.006308192251823,0.001644923110249,0.00750251027012},
{0,0,0,0},
{0.3743488116802,0.2935418104744,0.5988757978201,-0.2424752102127},
{0.02194101450937,-0.51935229499,-0.2160909622943,0.5948933739944},
{-0.01317637629956,0.2311056689709,0.1275177202003,-0.4497702817768},
{2.466422776913,-2.444091697175,-0.9943658589353,7.658559644692},
{0.4039215981861,0.1875809828089,0.2696702740379,1.279966383609},
{-0.005348539722884,-0.02430536139567,-0.0872083181999,0.001132451634558},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0.162110156418,0.1022300487673,0.3441476080248,-0.05193767730475}},
{{-0.007486774481487,0.00393855465811,-0.003225083209191,-0.01959890165999},
{0.008835658058084,0.006211316340899,0.005814423750445,0.00403235753698},
{0.0003443606726287,-0.0004723676830394,0.001359532706959,-0.002521539769117},
{0.04421693558591,0.1149878107224,0.1431460659316,-0.1389201169191},
{-0.06964223484879,-0.1423525648308,-0.2029600232535,-0.1652265936739},
{0.008681032309563,0.007032710575194,0.1526809941053,0.0959200195948},
{-0.1586469300672,-0.001499512250527,-0.2932714151472,0.2037536960455},
{0.4769857937333,-0.03131981977927,0.03241285903733,0.2033854555181},
{0.01067277158208,0.025505973695,0.1152481635542,-0.05153778309325},
{-0.1127343361933,-0.0299033710117,-0.1720877902903,-0.04110283402917},
{0.155757638678,-0.03896625132332,0.273397069235,0.2483510044858},
{-0.1137719915802,-0.06975901414302,-0.2663670596132,0.4104793798421},
{-0.4570031920548,0.02746873420562,-0.2721965499716,-0.2792120048787},
{-0.04838946653237,0.01316874470092,-0.05139690389153,-0.01190738256597},
{-0.1277843751693,0.1147477834559,0.1869775695226,-0.4156985296609},
{0.1601250379003,0.1118443773663,0.4258959169184,-0.2003849637601},
{-0.2269107055214,-0.03468016565854,0.2712243185396,0.02068919855183},
{-0.275909803634,0.07995170026803,-0.1777092557199,-0.2431534734964},
{0.03086836383197,-0.01776369039922,0.002128336337736,0.03238045118525},
{-0.01890713338334,0.04047769618142,-0.07813817433424,-0.03776584258132},
{0.0003127267805236,0.00173178441711,-0.0003244749345154,-0.007955741909127},
{0.003007368882227,0.002443796268808,0.006907900223322,0.0009747675246101},
{-0.0005626361795162,-0.0005377287624589,-0.002931822482674,-0.000363390767922},
{-0.001607041894313,0.0003776911081577,-0.001857401410895,-0.003418485489461},
{0.001742348835789,-0.0002471230727352,-0.004105999066223,0.002672409727437},
{-0.01941457536341,0.0002287449862779,-0.01686516974648,-0.006951509774282},
{0.0270283362971,-6.721449329788e-05,0.01800814348599,0.02019556715116},
{0.003305663330403,0.0004967040885466,0.002786129214083,-0.001950992631315},
{-0.003580299531167,-0.000582932596568,-0.000350702335972,-0.003498243010834},
{-0.00115984371526,-0.002932887077723,-0.001584651577548,0.0001022270077416},
{-0.01044064955044,0.0005907592643447,-0.01534667573466,-0.01067983979938},
{0.0007091022456544,-0.002223352276261,0.001675281233266,0.002699227206792},
{0.001365696273431,0.000664835744957,0.001116287033191,-0.0001233245998291},
{-0.00181378879106,-0.002502265892123,-0.005809566663373,0.0001015385653344},
{-0.1212032658016,0.03866212459025,-0.01775944202278,-0.1804371208701},
{-0.01197017703181,0.00930157326007,-0.01551512829012,-0.06316410449701},
{-0.02800830891655,-0.02002550906103,-0.04750468522861,-0.008405430652615},
{0.03359929053638,0.01584748261697,0.04539535879824,0.02023715112451},
{-0.003202540555517,-0.01902687336075,-0.01722521651235,0.08379848551599},
{0.07791005684897,0.03544748234536,0.1759969652584,-0.00590976376235},
{-0.2074898379838,0.03130857968305,-0.07333773690623,-0.1899785741928},
{0.008584166105512,-0.01205958473725,-0.02035905904106,0.0007774722878091},
{0.02599384064481,-0.009584807893851,0.02761618542509,-0.04557509422337},
{0.1242792228121,-0.04829015218894,0.001578500220067,0.2106538826804},
{0.05611475310917,0.006956365453522,0.05674669600634,0.02326927501674},
{0.03590615028825,0.002374017827978,0.02924976760452,0.02018120147649},
{-0.001123638955146,-0.01243994179089,-0.01278900541688,0.01442839262493},
{0.03837458019075,0.001563904770786,0.01552271246696,-0.001536290200549},
{0.1222409127608,0.0178132442488,0.1441340657481,0.1474451964794},
{0.07979075493913,0.0372350577777,-0.1502979727125,-0.1274752606871},
{-0.004777935294663,0.003027792051441,-0.01036040301724,-0.002046485080505},
{0.266023334906,0.0307193729432,0.1243686799007,0.07831682497479},
{0.1142700021891,-0.02755256511262,0.04399192924849,0.165404730177},
{-0.01200912909084,-0.01503355289587,-0.1135430777279,0.04947167495927},
{-0.002138962077517,0.01108071194323,-0.00559274721248,-0.02426116919969},
{-0.06919866922421,0.01089730312719,-0.01136927939915,-0.0773159534931},
{0.04256278213564,0.005627121081032,0.0459065915535,-0.2147848556272},
{0.2761327663412,-0.2350544060195,-0.1112284785063,0.7348506848213},
{-0.01064176185994,-0.01628263924503,-0.02973806441567,-0.008105992729286},
{0.04731681213446,0.0331625954676,0.05568308802359,0.2029897125374},
{-0.2804608630957,-0.02776499709797,-0.1534571588523,-0.1454797165283},
{-0.1221126983247,0.009621049985858,-0.07815652812153,-0.2026943120909},
{0.04440671485423,0.0026301821008,0.04811148203026,0.02293500482832},
{-0.04075175841038,-0.02046314958237,-0.02933323660655,0.006062412382813},
{0.03394138269362,0.0007941564820064,-0.001524150134515,0.05670027150663},
{-0.02994571805996,-0.001929184615098,-0.02296987813244,-0.04048034102734},
{0.1597063208669,-0.009523832915656,0.1894838169334,0.2074717748491},
{0.008769222331911,0.001044719907473,0.0105286206495,0.01151315994677},
{1.264962253055,0.344298616562,3.3558175921,-0.1607403597909},
{0.6555783154745,0.001694372670093,0.6679580186453,0.2805833156143},
{-1.369323103222,-0.5500425771973,-2.522870940592,-1.379877920891},
{-0.2395140772314,-0.1168612259014,-0.2761287917721,0.09717157468997},
{0.4069002319648,0.02086331873221,0.8839462361968,0.7395293936658},
{-0.09401273053551,0.08893685991039,0.07317812138916,-0.2573478628603},
{0.15844863153,-0.01714099284267,0.1931215399946,0.2484782255902},
{0.2337728285168,0.0803289811632,0.5055603381939,0.04520195800994},
{-0.2804988052749,-0.03757869446679,-0.3531779734016,0.1098046647381},
{0.7453840915018,0.09017206463048,0.424799117812,0.7029827096533},
{0.06811371476197,0.009675412913164,-0.1167903721069,0.264157539133},
{0.06987161749654,0.2891496820442,0.4075058997236,-0.1778171997213},
{-0.1543090877447,0.1414573678011,0.01630819912664,-0.3639674616132},
{-0.3536082628678,-0.258662095286,-0.3583405508284,-0.2282866615356},
{0.2555420662218,-0.04499126849799,0.07091003655698,0.497118469953},
{0.06031875943652,-0.001366810903517,0.01510568008287,-0.01231031230979},
{0.08090369768726,-0.003769081306213,-0.06066407464223,0.06041697222666},
{-0.03629704223552,-0.00373286093707,-0.03093267324446,-0.05417646833583},
{-0.0319250176006,-0.003840448221009,-0.02294513566308,-0.0158992729298},
{-0.01113708158435,0.001046635427081,-0.01270030725112,-0.01441861798724},
{0.001873581711391,-0.0004247845154014,0.004953533926706,-0.005563038620522},
{0.009573227748107,-0.0003312629829837,0.0001000832987168,0.003576596237526},
{-0.08597169128803,0.003613057005463,-0.07671527995098,-0.1103368912775},
{-0.05532003993713,-0.01027832591202,0.00526775024626,-0.05814805862204},
{-0.01590786551514,-0.001933034753155,-0.001358761479448,-0.0185812440358},
{0.01970358682073,-0.009835370724304,0.01413282762723,0.04415568188951},
{0.02840372400148,-0.006853513769473,0.003562740988429,0.02898715118443},
{0.003195158109992,0.002443775423288,-0.01462175057193,-0.02265365588831},
{0.01616004078073,0.003235212348814,0.01886217129698,0.007891087183679},
{-0.003228547358352,-0.002296826637937,-0.01155541334514,0.01066459951508},
{-0.01594365083242,0.0002244533848794,-0.001581738970926,0.007414088325152},
{-0.04995022234123,0.04851494310117,-0.06686487363609,-0.04468393673377},
{0.2052444582873,0.01162727603944,0.1241754270287,0.3835865206899},
{-0.3915184270857,0.03661326348805,-0.1984248391731,-0.2635159214841},
{0.1482930002918,0.01935261123737,0.06183072376425,0.060404632805},
{-0.007897822552647,0.1008775213929,0.1326050499255,-0.2041248998004},
{-0.2197402306682,0.03123460910352,0.01501484424849,-0.2746942288303},
{0.599561085604,-0.008573057457251,0.3611375632301,0.5305666511281},
{-0.2461691321756,0.0445808158446,-0.1900569774651,-0.2254972356373},
{-0.07131397005191,0.03953482909591,0.01983419943715,0.1819492559237},
{-0.04769209968628,0.05667246229589,0.01646480415166,-0.09549117423742},
{-0.2109672840355,-0.1071980319107,-0.2522083160893,-0.2192193721577},
{0.3124142612571,-0.01025091290731,0.2009520118956,0.2335059913956},
{-0.1881053538742,-0.01920283991595,-0.09152563152994,-0.1376118960022},
{-0.07792244344156,-0.06647578742143,-0.1804053899222,0.04629927856112},
{-0.01493907209106,0.0681890498011,0.03439684026484,0.009476955126444},
{-0.6497309007459,0.03732813721735,-0.9119427907872,0.4539991196197},
{-0.008121633184997,0.0012204362316,-0.008362186861535,0.009750138240797},
{-0.09342856156651,0.05276857354618,-0.05566262472283,-0.1181691714748},
{0.1300924095675,0.01581170391999,0.07170933307297,0.2086262557733},
{-0.2809572016011,0.01424079658311,-0.1600920366906,-0.1835505840407},
{0.1208781483375,0.02128014102356,0.06547407219838,0.05238396141982},
{-0.007185754471426,0.06216618126345,0.0855658847676,-0.1034084310759},
{-0.121465447577,0.03486218257301,0.0768833688999,-0.1909165446199},
{0.3151208201807,0.00879433415404,0.2140428997068,0.2758710651495},
{-0.1667043201669,0.02485866479611,-0.1424009447407,-0.1563014401081},
{-0.03677084400869,0.02277558942179,0.02749007047619,0.1040940183127},
{0.03170479309745,0.01449600431638,0.01240420870636,0.04343804482708},
{-0.09523281926238,-0.06707281225413,-0.1228086513755,-0.1293258837464},
{0.2313570126637,-0.005680930540188,0.1521237813192,0.1693423154182},
{-0.1329110052354,-0.01942291004747,-0.07048516153428,-0.0899893598037},
{-0.03641963382141,-0.04667491558378,-0.1210228270005,0.03228450767287},
{0.1929613869102,-0.04630472959294,0.1018456372272,0.2130821819582},
{0.3109156055045,-0.04369347162233,-0.06133290390374,0.2260541384778},
{-0.02248463166167,0.01363583577131,-0.00303873309761,-0.04834491799343},
{3.820433896371,-0.1510730334223,2.338715350822,4.264940407037},
{-0.7507046412387,-0.08281086797027,-0.6048972952678,0.2033154933019},
{4.372762255182,3.579830217251,16.2867479031,-2.121027273528},
{0.7533987703739,-0.1057103943625,0.2708754687723,0.4848140249656},
{-0.3328384714463,0.04418228384085,-0.856534761712,0.08235255315349},
{-0.5541827815018,0.08453320326871,-0.1098692636754,-0.9956846241573},
{0.1194738683552,-0.1360616078151,0.178157009808,0.1907226655598},
{-0.05370604327272,-0.0585162661576,0.1567495812834,0.1164009343215},
{-0.5424592468357,-0.03779453998635,-0.565787401312,-0.5726824693766},
{0.3431245590707,0.1966709913186,0.8152996684969,-0.274370441977},
{-0.4954801692916,0.01613089060405,-0.3210009646417,-0.9232811158299},
{0.2676196782029,-0.3071059198572,0.06122444039229,0.6746965939222},
{-0.2139031655078,-0.0386066054084,-0.04941970114665,-0.355619165822},
{0.3060195953885,-0.01606673232134,-0.789380508434,0.2288062413362},
{0.2779728019472,0.01420679994471,0.1623711264697,0.6242863074774},
{-0.4874265354953,0.02766486771363,-0.9675350333171,-0.3136067985657},
{-0.2690619076061,-0.1045802653533,-0.5671042851274,0.2557197347405},
{-0.01437147860066,0.03356524602815,0.03506175687902,-0.0480624685487},
{0.09284998610491,0.02189792017304,0.05620679787613,0.04725510084356},
{0.09276223745137,-0.01221863186338,0.01440076750716,0.1061131242373},
{-0.02163462698183,0.004594405237832,-0.005075221966816,0.01648565715633},
{-0.03747785341051,0.01887053909974,-0.01426160310658,-0.02669953630435},
{0.01282645379206,0.007873292354726,0.02709187276924,0.09873152095454},
{0.246529212684,0.0073940182337,0.1236069327541,0.2594110899808},
{0.02576685593699,0.01513627294389,0.03118484538347,0.01456651799486},
{-0.08775180542892,-0.01759764073745,-0.06900273359667,-0.03995049396924},
{-0.009385514450984,-0.01279384115378,0.01548567328204,0.008496864768247},
{-0.08774570511942,0.0004354962448346,-0.08071220636487,-0.01927202858542},
{-0.06942705336232,0.01012884803311,-0.005851038788671,-0.08248726117508},
{-0.02012774570704,-0.003484300724555,-0.01779636084523,-0.02530857100543},
{0.009638595918119,-0.02274384407314,-0.07110625799276,0.0229405290355},
{0.1095479315757,-0.1846226352696,0.06393298015494,0.04812816790711},
{-0.9162645764793,0.1121659273443,-0.8309328241273,-1.063392663792},
{0.3652229485396,-0.1812338289423,-0.008817030499095,0.5571281183748},
{0.004908524947942,0.09359446342193,0.1036493794152,-0.2997182895176},
{-0.3339524468775,-0.05242575042594,-0.6105312227761,-0.3483238368557},
{0.7081849849791,-0.05565093236951,0.6047279860933,0.3969676560552},
{-0.8688708685436,-0.08403387302729,-0.7542618148909,-0.4648830707466},
{0.4604839945735,-0.2202425840695,0.400357439974,0.7740589545701},
{-0.2786519925167,-0.08603343806989,-0.8402961554882,-0.5398063185846},
{0.03509487617042,-0.1955163883721,-0.08924982786743,0.4945903728078},
{0.234161474623,0.2579970600907,0.7887637480652,0.255071769847},
{-0.09958034452206,0.01993562587049,0.007265362843188,-0.1836382919449},
{0.0856328594029,-0.06861982189465,0.06389308496063,0.2878866388078},
{0.2786939751872,0.1116731410903,0.6847899253723,0.2285780520579},
{-0.4020006569889,0.1214309889268,-0.02284563920916,-0.3647555287474},
{-1.656169643039,0.3086734715261,-1.681422420654,-0.008088539780948},
{0.01021892716635,-0.0075841880445,0.01966372766092,0.07175744893374},
{0.07095824577008,-0.144909072115,0.04113672801769,0.01251973747344},
{-0.7325501436351,0.1053308714817,-0.6871495939262,-0.821744907877},
{0.2174603515135,-0.1499219980359,-0.06125613080886,0.4139623956959},
{0.05212880714502,0.08762576387299,0.1136725639274,-0.2327667860613},
{-0.290570161791,-0.02854486392461,-0.5045995989228,-0.328942532425},
{0.5739815537277,-0.04062870562447,0.5220616894213,0.30002402156},
{-0.7414715242177,-0.07617631104686,-0.6559192489904,-0.374634990311},
{0.3325116564639,-0.1792676436913,0.2900299534323,0.6046330206591},
{-0.2486495419852,-0.06731456958003,-0.7114832358268,-0.4331093801075},
{0.04003172244353,-0.1619603736678,-0.07208328988187,0.4352973521085},
{0.1555702505778,0.1907419488012,0.6251614694148,0.156391475022},
{-0.006272487135898,0.01508197755449,0.05796059719668,-0.09911559163092},
{0.01860043786726,-0.06552044153622,0.0254073372676,0.2059605505535},
{0.2310118934102,0.08361487841337,0.5588290111273,0.2068139980428},
{-1.44521800938,-8.286715432759,-9.312132090322,4.020960363062},
{-0.2052621903395,0.395694002574,0.6072204283677,-0.1140305270223},
{-1.409384459003,1.089397160308,1.459881988371,-3.011932530932},
{4.19036427329,11.71829801877,20.37269365084,-7.506150501039},
{5.789255872444,0.5108587494287,14.14640626124,3.593878945959},
{0.04421693558486,0.1149878107236,0.1431460659357,-0.1389201169192},
{0.03028557152575,0.07875877240894,0.0980452480721,-0.09515076252538},
{0.03187967551058,-7.270917770593,-11.15363518443,8.331816823047},
{0.1508262427415,-0.1425274342515,-0.09770729859674,0.2034121374862},
{-1.195371351065,0.002164635458303,-0.8223276068455,-1.860248938649},
{-4.292013608087,2.397538908513,1.215835481865,-10.07677782765},
{-3.594970731818,0.2217305038604,-5.73622794229,-3.898850819585},
{0.1654356522206,-0.2210293158149,0.2452456971392,0.2153420892429},
{0.1133120876014,-0.1513899383827,0.1679765004997,0.1474945778197},
{-0.006557129236472,-0.02251067957119,-0.03562729389623,0.0319342629011},
{-0.01420398765993,0.03458232354034,0.02823445398367,-0.02332294434693},
{0.07025516658503,-0.004724574048989,0.07238621729851,-0.065006949237},
{-0.1667567722443,0.177660146888,0.4728772021549,-0.1416753075677},
{0.4470551000139,0.0637965028907,0.8872925409942,0.3371773218954},
{0.008835658058335,0.006211316341008,0.005814423750762,0.004032357537158},
{0.006051820429617,0.004254326149814,0.003982481916911,0.002761888651605},
{7.029936962981,-0.2477039214389,5.911716580569,14.48085402598},
{-1.188725782495,-0.01026138754265,-0.9622250997385,-1.208585012301},
{0.489050874769,-0.04278610103965,0.3351112403557,0.8146749696802},
{-5.25696080885,0.8388395145758,-7.098340637259,-5.162630524131},
{2.49608041589,1.629210208725,11.89576180044,-0.5310494157983},
{-0.06964223484938,-0.1423525648309,-0.2029600232545,-0.1652265936727},
{-0.04770015960865,-0.09750175418621,-0.1390137109249,-0.1131688968184},
{-1.007719376804,0.08144860038478,0.09335254198134,-1.515765106159},
{-0.1923839920763,-0.001308127092945,0.03115287102377,-0.1508232579588},
{0.06318768247816,0.1209316200985,0.02872355247215,-0.0987141258043},
{-3.594970731814,0.2217305038593,-5.736227942293,-3.898850819572},
{1.499285626116,0.7546847850273,5.506425580387,-1.123795445469},
{0.003560697290275,-0.1150391651473,-0.1078203445769,0.02012198421575},
{0.002438833696253,-0.07879394667265,-0.07384954915147,0.0137821806091},
{-0.0006898280101456,0.009596391542963,0.01006207917664,-0.002095226289399},
{-0.07527189846593,-0.00068866530292,-0.08154724193839,-0.08146923435473},
{0.03272829926529,-0.01681513503682,0.02403427479752,0.07702336929161},
{0.07934216750356,0.06296609199582,0.2966848871018,0.1570861999364},
{-0.08213586947748,0.00175530092252,0.01379165760816,0.2164809885462},
{-0.007486774481464,0.003938554658102,-0.003225083209174,-0.01959890165998},
{-0.005127927593059,0.002697640106301,-0.002208961044478,-0.01342390489583},
{-0.0007465009737618,0.0009060376250993,-0.002702271490363,-0.001004370249198},
{0.07291376495683,-0.009259668246465,0.03621972814558,0.07380075299925},
{0.007253191301269,-0.0005934122993787,0.01250991533835,0.01028687865791},
{-0.02173130073174,-0.01751486795443,0.01073696622751,0.019708058335},
{-0.02710798856653,0.03649805510495,-0.1472687708492,-0.2537794225044},
{0.0003443606725788,-0.000472367683044,0.001359532706924,-0.002521539769142},
{0.0002358634682331,-0.0003235395004861,0.0009311867612364,-0.00172708198852},
{0.4161940467665,0.2740501562315,0.578040079859,0.269886428635},
{-0.02657314681586,-0.008994528342977,-0.1486367003731,0.04130514991785},
{0.2631951179767,0.005565678358936,0.1624858988478,0.4664752686785},
{2.144597966785,0.8400754892174,3.695984438254,1.001000922387},
{-0.1091829746046,0.780034985425,0.6285498350126,-2.817791300122},
{0.253513095969,-0.04930095565572,0.2548404469033,0.1719294394739},
{0.1736391022902,-0.03376777696405,0.1745482467432,0.1177598869733},
{0.7999083219122,0.7086225874602,1.553610328192,0.1860094322348},
{0.2556956298089,0.01861063307904,0.3218461856512,0.1775294374196},
{0.2569720662366,0.1173526288416,0.3153673792331,0.02561766257192},
{-3.389855407614,-2.561882671158,-4.33374307788,0.1978876937946},
{-0.2490391938888,-0.6679633989368,-0.8487635270372,-0.0882728906796},
{-0.2633009513821,-0.01840181537459,-0.3127454603343,-0.1378739368218},
{-0.1803431126732,-0.01260398280384,-0.2142092138098,-0.09443420083542},
{-0.842372618731,-0.02893531882989,-1.237968672314,-0.4604201613495},
{-0.005282297475221,0.0374320824636,0.1413669571462,0.2594861718232},
{0.131957780343,0.07928631245285,0.2859812599839,-0.05458111636344},
{-1.575820601749,0.6217193919348,0.8726557210088,-2.299653154857},
{0.6892856106001,-0.2979849618816,-0.3119518813507,-0.4162290784053},
{0.0954063629273,-0.04250410354346,0.1908981362844,0.1560946024796},
{0.06534682221502,-0.02911239892663,0.1307521447231,0.1069141084933},
{0.0007241649225969,-0.0003885361857132,0.002278088982328,0.0009354414510197},
{-0.002772216169634,0.003985263547806,0.00372413384067,-0.007487915562112},
{0.004638433665701,-0.01662491843851,0.003982344905179,0.01182834794893},
{0.08568257426201,-0.01255157806592,0.005130049183637,0.1361083666767},
{0.01646807668363,-0.007707459433541,-0.02215209918329,-0.006449376390202},
{-0.001350499242371,0.00183708209805,-0.004859661721971,-0.003288651427839},
{-0.0009249994569018,0.001258275376747,-0.003328535339035,-0.002252500919113},
{0.001517152141842,-0.0005699036864121,0.0009610335857731,0.002215965067293},
{0.004093737770011,-0.0008504353662515,0.004606740741564,0.002953760268362},
{0.001904185155807,0.01007950607464,0.0133014704279,0.00177000954378},
{0.01822041420682,0.0232271578674,-0.05854743783546,0.002939946481818},
{-0.01785052711346,0.00479058159777,-0.01477961137103,0.002814819897686},
{-0.003958979568399,-0.0004428115851356,-0.003931926562543,-0.00420280925784},
{-0.002711629770529,-0.0003032955983292,-0.002693100314936,-0.002878636402771},
{-0.001880886376745,-0.0003980423516961,-0.0005032439390007,-0.002331013968347},
{-3.363605384438e-05,-7.541301763216e-05,-0.01000155790855,-0.006919520196126},
{-0.01687371673905,-0.002555537325022,-0.006272494835551,-0.008765538643029},
{-0.01976346116531,-0.01928815433886,-0.02692056624759,-0.07199210488165},
{-0.05564070272122,0.03042031497515,0.005660011619668,-0.05602444973777},
{0.003353350166127,0.002095870868002,0.001494335233917,0.002456319738765},
{0.002296815122267,0.001435527954274,0.001023517256761,0.001682410736019},
{0.1109962870106,0.01046817829513,0.1828120477052,0.1549546576812},
{0.003813107912701,0.04395701344682,0.06135600390361,-0.02288350113419},
{0.193035146663,-0.0275695825644,0.5540977001236,0.2878033232266},
{-0.04275619497662,0.4894910355632,0.774721891677,-1.139956679239},
{0.1353527369982,-0.1248191715229,-0.1794454940298,0.6185966566602},
{-0.05120417747188,-0.0157540623898,-0.1447702938665,0.02300493850092},
{-0.03507135351666,-0.01079045340968,-0.09915773293419,0.01575680678065},
{-0.1374214864418,0.0009434468538253,-0.03204856129769,-0.1244943078221},
{0.01889961119123,-0.04908591278312,-0.0176124459983,0.03962350067505},
{-0.02776082906831,-0.02215298109536,0.1482582530151,-0.1201916090746},
{0.2390750158169,-0.186311294222,0.07032452776581,-0.5812843405616},
{-1.593072730473,-0.1843510515438,-1.317597798367,-1.229392807676},
{0.04443817715282,0.03486813506999,0.02780052972142,-0.0319972668899},
{0.0304371068437,0.02388228367061,0.01904145821562,-0.02191593565375},
{-0.08014761925771,-0.003207056396301,-0.09543428778548,-0.260801348633},
{-0.05761526722894,-0.02712314094417,-0.1484825234826,-0.002541572255025},
{-0.1950369512177,0.1390780627012,0.1542731569244,0.06437970996514},
{1.100373734536,-0.2458793851417,-0.37539418404,0.5467570402589},
{-0.1566591843477,0.03969256325915,0.1668858218024,-0.328148834649},
{-0.05459649656235,0.005545704908839,-0.005440083639802,-0.07033599046835},
{-0.03739485968201,0.003798427920552,-0.003726084587468,-0.04817533467837},
{0.3937405788022,-0.004953325171768,0.3320858235878,0.4511027803018},
{-0.0444438836975,0.01229777978206,-0.04601264564472,-0.1933083657474},
{0.219952308928,0.06408447192365,0.05402160325254,0.1140109712718},
{-0.7603844729739,-0.1867286753916,-0.3192569676263,-0.08305120621237},
{0.5270250304237,0.2261328121911,0.8543359957484,0.319154758234},
{-0.05761438282442,-0.01996355221131,-0.06887893939752,-0.02586089690274},
{-0.03946190501312,-0.01367366554101,-0.0471773545195,-0.01771294262122},
{0.1525679441679,-0.04016811514218,0.1276160088602,0.1608248714551},
{-0.006034911792889,0.02624598465027,0.02224289328451,-0.02024591528331},
{-0.3131320149612,-0.03305591617358,-0.2716000669734,-0.3156275903586},
{-0.819489718269,-0.3550113248252,-1.347153720239,-0.2196550398102},
{0.03153437572286,-0.1941174110573,-0.1022759624243,0.2232021639224},
{0.03678912770931,0.03129544211614,0.06290032148484,0.004474235997495},
{0.02519803201959,0.02143523376609,0.04308241085054,0.003064545124008},
{0.08061009106453,0.04309843779789,-0.0103672036938,-0.1564031646243},
{-0.007450070110912,0.006718692536722,-0.02955760585459,0.006251702428964},
{-0.05288058637994,-0.07278400821286,-0.135828633278,-0.3054503389604},
{1.17602308133,-0.1715140857845,0.3398079905487,1.126807387073},
{0.1956709791438,0.1369235899018,0.2300428557781,-0.0318055635509},
{-0.02112079769457,-0.01127751486789,-0.01732488141339,0.04696944363125},
{-0.01446629941299,-0.00772432505019,-0.01186635682261,0.03217085096145},
{0.2059090243014,-0.009458192784215,0.1993720757442,0.1582045121386},
{-0.09433905582571,-0.02587996843691,-0.0304807753363,-0.2693283431743},
{0.03197527219825,0.01467190184191,0.05016515900322,0.01842983732477},
{0.1212247004733,-0.1051263148332,0.03749861963447,0.1691008653971},
{-0.003523014375233,0.1094983100576,0.1389756740985,-0.02411115477793},
{-0.02151598260386,-0.0135606936059,-0.04645931661318,-0.001451621131206},
{-0.01473697400109,-0.009288146062766,-0.03182144890353,-0.0009942610225906},
{0.005757021940274,-0.008189383070671,-0.009600838811586,0.02537694884997},
{-0.06181431178327,-0.007578179679211,-0.1682155198984,-0.05176318039005},
{0.05569839258095,0.04258671993323,0.06368285307825,-0.02363179150639},
{-0.005583720707156,0.02068298684589,0.1188564963785,0.2227255789796},
{0.2822406466072,-0.03455043796625,1.483921173673,1.016852408384},
{-0.01456225564847,-0.003570485985199,-0.01172969991024,-0.005400373129348},
{-0.009974147443824,-0.002445538282116,-0.008034040824458,-0.003698885608403},
{0.0136702443316,0.006216589504965,0.02482457548261,0.02401371054709},
{-0.04985472638883,-0.02666355289445,0.0008245722703798,-0.1600932194662},
{0.0136702443316,0.006216589504965,0.02482457548262,0.02401371054709},
{0.1508262427415,-0.1425274342516,-0.09770729859663,0.2034121374862},
{-0.192383992075,-0.001308127093037,0.03115287102557,-0.1508232579591},
{-0.01482103914312,-0.007885915407454,-0.03247552060314,-0.005381338826945},
{-0.01015139640821,-0.005401311781743,-0.02224350668123,-0.003685848415405},
{-0.0001103974926973,0.0001420873404631,0.0002091404079787,-4.24049147596e-05},
{-0.01080258811443,0.009662277455142,0.005435198339898,-0.006468794672266},
{0.004645867944523,-0.0003567275315586,-0.0005429696462448,0.002516605860432},
{-0.02420206197763,0.006326310288137,-0.02436751629155,-0.02353350502769},
{-0.05429191866625,0.05174756763717,-0.0670384597069,-0.08668790145769},
{5.511875927139e-05,-0.0009129050215769,-0.0003850349277752,0.0007815686037712},
{3.77525738576e-05,-0.0006252773957018,-0.0002637225463817,0.0005353209475011},
{0.0003796953696491,3.097995906435e-07,0.0004350263026557,0.0008382590325869},
{0.004919629325449,-0.004219550609373,0.008850652835258,0.00642775096851},
{-0.003051503035828,-0.001424210812276,-0.003338977833181,0.005160082479736},
{0.01049476726989,-0.01097636360994,-0.01983176070811,0.0135235410539},
{-0.03670771965349,-0.01607682396364,-0.01405703642965,-0.02569253950918},
{-3.545182091092e-05,0.0003243546133661,-0.0001891340219563,-0.001046243399296},
{-2.428206847606e-05,0.0002221606882809,-0.0001295438472635,-0.0007166050492829},
{-0.01284002920234,-0.0130772990597,-0.009141651222497,0.0271264423885},
{-0.1814913497425,-0.03694095530225,-0.1958808953687,-0.04254235285844},
{-0.003633736724701,0.0008214927343322,-0.002827108590404,-0.02526234620342},
{-0.1548282305031,0.1388637221408,-0.1802707200257,-0.6368466196585},
{1.360478096397,0.205922714274,0.7626480922353,-0.124593994796},
{0.009892184009471,0.0006277476635345,0.009543807608921,0.01107948017639},
{0.006775468322557,0.000429964141865,0.006536854355858,0.007588684854018},
{0.909468705897,0.132530000216,1.072353104142,1.09698781696},
{-0.3317540930646,-0.04998217122374,-0.03849822417641,-0.4114342726991},
{-0.68187696931,0.08978420417515,-0.5896922382858,0.01092614152063},
{5.357197053199,-1.172720528533,-1.047651722179,5.67363406485},
{-2.563128666937,0.8307243383726,-1.985825692625,-3.712584672533},
{0.1222409127611,0.01781324424864,0.144134065749,0.1474451964799},
{0.08372665038957,0.01220085190664,0.09872196026466,0.1009898579628},
{0.02336564883209,0.6249748209501,-2.305303661757,-1.167930893054},
{-4.781008729481,0.1023131287171,-1.421949887192,-4.614207747899},
{-2.053815230765,0.1538947032655,-1.392031449086,-2.460513700544},
{23.80167566041,-1.468422936624,-4.610250516929,20.47293249488},
{18.68416543784,1.842217873991,25.64982308106,14.63481628887},
{0.07979075493979,0.03723505777784,-0.1502979727113,-0.1274752606847},
{0.05465120058331,0.02550346356512,-0.1029438142371,-0.08731182010756},
{-0.003272558335471,0.002073830118036,-0.007096166264743,-0.001401702073303},
{-0.1372059546683,0.01326877671261,-0.04433354703725,-0.1696890157831},
{-0.05734401337126,-0.0004472821874256,-0.06014298553446,-0.07696913347701},
{0.7716560133188,-0.07479586286446,-0.04906943528677,0.7056730050769},
{0.2839216919083,-0.07458538910445,0.2533231008794,0.3786067640624},
{-0.004777935294648,0.003027792051428,-0.01036040301722,-0.002046485080441},
{-0.003272558335497,0.00207383011803,-0.007096166264755,-0.001401702073322},
{0.1349154475276,0.01501517542196,0.1695185650852,-0.02559862915197}},
{{-0.0156842314086,0.06918776777142,0.03916009592987,-0.07582275631012},
{0.01029251025701,-0.04834846274192,-0.04847381086226,0.06945948695685},
{0.01310406742891,-0.01552888043039,-0.0247855873692,0.02658797127142},
{-0.5197026293241,1.670403076728,0.6007707863074,-0.7581095643329},
{0.1675609333796,-0.9394307010341,-0.5733546365996,1.188372356029},
{0.07060106561224,0.6692770218984,0.933770507961,-0.9125798979693},
{-0.2598622248326,0.9492488746247,1.075096188945,-1.48563101454},
{0.2988756695078,0.5459664851267,0.6795863277838,-0.2178729423592},
{0.3934167586104,-0.3651841593484,0.03562880320477,0.3688446132709},
{-0.4445474659903,0.8669264445222,0.2982179972753,-1.559975885905},
{-0.3028496938173,0.05008573555566,-0.2364551889414,-0.4293436844033},
{0.1298681899791,-0.08086055877585,0.07237914599264,0.2685802264},
{-0.1686902369204,-0.07512145531787,-0.2140974485595,-0.06517169090357},
{-0.1141677210089,-0.1364586178883,-0.2457383664435,-0.09308884715455},
{-0.1669801523697,0.09386794304636,0.2481936292715,-0.5570846518327},
{-0.2440937454163,-0.7587795592391,-0.7452320317159,0.497607351635},
{-0.430808860961,-0.8213841286976,-1.328178188386,0.3336064466916},
{-0.711099169381,0.7708083804755,-0.1278543004794,-1.072588105654},
{0.7508040408003,-0.5655698199844,-0.1885158577755,1.51298024206},
{-0.09877173317245,0.7391008232429,0.5215708328184,-0.8113717755158},
{-0.002191596163122,0.01767628690253,0.008697263311309,-0.02712319615689},
{-0.00809064790781,0.0139110768924,0.007763997765475,-0.02628837101935},
{0.009458572234853,-0.02462733645453,-0.02160484485601,0.02854998667053},
{-0.01043108370227,0.02095568146897,0.006339539654337,-0.03122451179619},
{0.002855737162394,-0.003281646370458,0.002069294359338,0.0002680511050364},
{-0.002189292078682,0.01894223260418,0.009708916798442,-0.02831156306694},
{0.004939403569759,-0.01153806426207,-0.0153861433635,0.02282051901489},
{0.008498804647827,0.008624831294214,0.01260293938501,0.001609562508333},
{0.002398499763263,0.00455657566642,-0.002646573495383,0.00142557642192},
{0.007417402620541,-0.01573683720215,-0.004110187688815,0.02819112941362},
{-0.005898189440847,0.006141360622663,0.004395427161754,-0.01358390491255},
{-0.006210842487469,0.02825832104957,0.01630531873468,-0.03287485895906},
{0.002947004788944,-0.01256346848573,-0.004900544838354,0.01734634880587},
{-0.005435436539635,-0.0008334409309571,-0.005652798446894,0.001003340070425},
{0.005454439835677,0.02777374919985,0.06707395445443,-0.08681616827988},
{0.01258174943891,-0.04093430220185,-0.0209360723055,0.01434822938669},
{0.02143136607861,0.03630678586089,-0.03850537266761,-0.01193099955883},
{-0.06985209732209,0.4850335930472,0.4137408022058,-0.5679929764633},
{-0.07678328324769,0.06036029531304,-0.01759422331406,-0.1326381572989},
{0.09228256684966,-0.02469756825092,0.01685027705228,0.05891231895378},
{0.008991468300924,-0.189893400838,-0.3050885447716,0.2469910749815},
{0.03998356574591,0.04704881170487,0.06320268789202,0.04762568742494},
{0.01215984811154,0.02116521545874,0.05111829481582,-0.005870332021064},
{-0.02452615072896,-0.1466791484813,-0.1151864305132,0.1345255257716},
{-0.05708370359424,-0.01796224966312,-0.09811713860009,-0.001755260010167},
{-0.1190075820913,-0.06575494503346,-0.01095135079381,-0.1105263973048},
{0.06998356218529,-0.3937163069187,-0.369884656542,0.543101721421},
{0.09119578126454,-0.06881862465453,0.01302934647034,0.205656431748},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0.1536105248385,0.3003429842099,0.2974489226521,-0.2364456435029},
{0.06920116644039,0.1583031478468,0.2694677729628,-0.2094443706344},
{0.2026161310194,-0.02752228138019,0.08271672837726,0.206272663903},
{-0.1431304294272,0.8092547480591,0.9460750465967,-1.054394908873},
{-0.08225905807607,0.06023780817905,0.05006120185877,-0.2543937504752},
{0.3155969656462,-0.01905771805184,0.1355349241199,0.207882431935},
{0.476038958512,-0.7924666266907,-0.3523541435227,1.379611320128},
{0.0444983209792,-0.03363647668886,0.2124722563558,-0.1248901150311},
{-0.2309017117106,0.5697089951387,0.3975457193138,-0.7723183094513},
{-0.02423363574694,-0.02364357946742,0.04535129764834,-0.03406301708751},
{-0.09909419013348,0.07269744284002,0.0142381186221,-0.2008241593344},
{-0.04030884879347,-0.003263785367472,-0.03173509366142,-0.003141449508151},
{0.05865781791234,-0.7010998835748,-0.8107370778955,0.9558349581809},
{0.1713522879703,-0.1513195655326,-0.06100337996067,0.3895327080003},
{-0.03927499817461,0.107851513642,0.09370410263346,-0.08687644463128},
{0.09930235274873,-0.109533189456,0.07257837918886,0.1257353958036},
{0.002214435535433,-0.001793261677103,-0.01531323820268,-0.005907037053298},
{-0.1327668898129,1.412088338727,1.308078906216,-2.384374477343},
{-0.3656067162485,-0.3257541636162,-1.165414412657,-0.6101997367173},
{-0.4077486559713,0.1904373451782,2.529146637835,-0.6402999979031},
{-0.1787908240082,-0.5386367458013,-0.4297707480063,0.4941649762932},
{0.02651603179938,-0.2464303763323,-0.7464342381742,0.5574083935746},
{-0.1132486369042,0.458180217646,0.4609022821623,-0.7358749121768},
{-0.09314627475369,-0.364087533924,-0.3184514113503,0.08038753566679},
{-0.03108573177506,-0.2413186653978,-0.2024080453635,0.1728394559758},
{0.008590440809782,-0.1163457050276,-0.03538122008471,0.222826254143},
{0.1170027412823,-0.03915399745147,0.1264459627735,-0.114444457672},
{-0.1348833407855,-0.2010541331039,-0.3173950948318,0.03466539591958},
{-0.4941830222693,0.001899401828673,0.02161505953281,-0.3605857655919},
{-0.3799334392392,0.3494901630044,-0.1553251279919,-0.5996325714552},
{1.152589918325,-0.6089409647506,0.9468658407002,0.8252584902719},
{-0.0207997711711,-0.2459927325794,-0.3103754646501,0.3249724850468},
{0.3286186612637,-0.2496472823252,-0.001939439155548,0.4962691489597},
{0.03220885738813,0.403288870972,0.6145814435409,-0.6279858807068},
{0.003144029031391,-0.01311368193691,-0.03586125828516,0.0156940935532},
{-0.03578829345837,0.0005203200202323,-0.00655750949391,-0.02676645947029},
{0.0005056680031313,0.03380310572158,0.03712118241309,-0.0358960679958},
{0.005139971335435,-0.02201392381387,-0.008355767025289,0.04224367690056},
{-0.004346941235401,0.01211381440191,0.01917783641688,-0.01052095133456},
{-0.04532919051992,0.04209039075222,-0.02401872333525,-0.03903316865758},
{0.04298469456767,-0.04002105701178,0.006458798181676,0.06634025413503},
{-0.003178179653745,0.003463119798461,0.0130503482699,0.01600113874372},
{0.005794144161317,0.01533147127552,-0.00387168883778,-0.008176733334938},
{0.001059484331566,0.009016874564096,0.01286241511319,-0.01242643839521},
{-0.007675228447931,0.02730217670473,-0.003686409210871,-0.002819566045204},
{0.003666744270798,-0.0254217200542,-0.0133552707997,0.03633041122386},
{-0.01133325299961,-0.002541131211484,-0.004349064667229,-0.01774023629391},
{0.01155355035858,-0.02419843910372,-0.0156418848865,0.03971749841234},
{-0.2111356210048,-0.01661341092749,-0.2474876461062,-0.09731555182808},
{0.02527276558679,0.2828031029416,0.3745555290468,-0.1979946944286},
{0.01356104892666,-0.04605896044843,0.05992474733301,0.1745312176377},
{0.005757966693973,-0.1151328434243,-0.07219691713266,0.2249681260243},
{0.06605813198003,0.126658817889,0.07459628740012,-0.2112538777145},
{0.0446727037682,0.05193845341244,-0.02152808137503,-0.01544564439637},
{0.452424965149,0.03395984918608,0.4343675340484,0.4651946846638},
{-0.1092459056296,0.05850698588819,0.005148916248298,-0.1668644744977},
{0.02073833613491,0.0224454076486,0.1792644114943,0.4385694560787},
{0.1414566946119,-0.08284116129807,-0.02551896749155,-0.03235612044994},
{0.4457869422398,-0.2115425659231,0.0199912196396,0.5773093245465},
{0.1132104738401,-0.03256069851121,0.04359004864,-0.02609329021798},
{-0.01866211564144,-0.1743730925635,-0.1332097605398,0.01162911227263},
{-0.02383528888749,0.02507621147545,0.09115427621322,-0.01420385102618},
{-0.07809776150859,0.144223422033,-0.1182328833244,-0.1626402697398},
{-0.1334919108728,-2.136718099483,-3.45469699722,3.105614960817},
{0.004733442204551,0.07576512738946,0.1224988725193,-0.1101208967125},
{-0.1446951192835,0.001581628973168,-0.1408324866923,-0.10905354112},
{0.02764677312579,0.1836460504997,0.2662513609274,-0.1384737659653},
{0.02013100458895,-0.01405048076399,0.022627929859,0.1158048989824},
{-0.03588273717938,0.1960301600427,0.1856071030097,-0.1658303182085},
{0.003098868879642,0.1183061105344,0.04091036325467,-0.214624132969},
{0.06109445229795,0.02820124101297,-0.009543202076138,0.00834685485233},
{0.3228953456362,-0.05347403935675,0.1820765740397,0.4289585841197},
{-0.05466977166843,0.06363978159248,0.03524398135062,-0.09025233274239},
{0.02060802007642,0.02669756899886,0.1485042194553,0.2914538010733},
{0.08550373855194,-0.1274841333926,-0.072920185399,0.04241004963403},
{0.2936428453407,-0.164372802404,-0.03991939456329,0.4203723097333},
{0.02174910125812,-0.05562863066804,0.02559397863505,-0.07313782783052},
{0.02685229849301,-0.35400224455,-0.3103397823019,0.3220373604333},
{0.02923593630745,-0.01717075693584,0.06941859410437,0.0932159600313},
{-0.005302733428116,-0.06077130153354,-0.1143080735045,-0.007033553333886},
{-0.04417564510112,-0.170992737521,-0.2083685840099,0.2090663669806},
{-0.01921503309714,-0.08960018497679,-0.108921745287,0.08183442378666},
{0.3759333749538,-0.8064787497274,0.3554239827575,1.826679955044},
{0.2053798792674,0.07071613134168,0.8298827045459,0.1201873095253},
{2.461301769574,12.16800018961,12.87017037133,-11.50472987659},
{0.1076417200847,0.006922517423134,-0.1235472373046,0.290187216484},
{0.1723206951693,0.4004977740218,0.9363266177739,-0.7657423333938},
{-0.5589564919553,0.4226214175545,0.1144874765805,-0.9590469372946},
{0.1579130217484,0.1306069167149,0.3124223401731,0.6233897817884},
{0.4216244792635,0.3099906929743,0.8962569813723,-0.01276168032991},
{-0.1196204286112,-0.1611418693596,-0.1564737660251,0.07182540162085},
{-0.07978219001513,0.08555421094996,0.2035001778179,-0.1244821583455},
{-0.009671302846263,0.8605129890247,0.6771825510936,-0.5353123218328},
{0.6993848723886,0.4996435125922,0.4721986223258,0.2846178972039},
{-0.1166735420858,0.1551118582566,0.2315352102088,-0.437995477368},
{-1.825093186518,1.528389082294,-0.8887414828701,-2.025626600047},
{0.3779749305734,-0.7879097041633,-0.3133519528062,1.308898988815},
{-0.3110370013554,0.06862470111895,-0.1119351734825,-0.6758646869218},
{-0.1821847410662,-1.002514248358,-1.385646746269,1.083691070342},
{-0.06986050153859,0.1117292974991,0.02029489431728,-0.1887765092478},
{-0.02306263803897,-0.004128463836298,-0.0226378412698,-0.04393282859058},
{0.004666849654712,-0.0507780303512,-0.04012971622152,0.05686139550756},
{-0.02906367756348,0.1143170382671,0.07465366788424,-0.1093928005016},
{0.05583027659804,-0.05722705493227,-0.03075993687597,0.1314584646366},
{0.009089764783566,0.0282287743414,-0.005942888421279,-0.0348085503068},
{-0.02959777986365,0.07050105121772,0.002898016841886,-0.07319931594318},
{0.02773017844022,0.03926037025591,0.02631645217062,-0.0103670252453},
{0.03868504931636,-0.01112228232136,-0.0105573494503,0.115364183098},
{0.1603148960145,-0.1434765380522,0.01465185669785,0.2880012942813},
{-0.02090099527541,0.00551725073475,0.02554045112349,-0.007036441957516},
{0.009145251465869,0.04965461710545,0.06815155924334,-0.03750643505375},
{0.01014951086335,-0.02260693615019,-0.002036952353665,0.003947094173377},
{-0.06396961915322,0.09119456928618,0.03254433616115,-0.1524939110083},
{0.1855330565892,-0.6165605093638,-0.6640906816852,0.8603668153039},
{-0.02821680629908,0.2192655035342,0.4128232325621,-0.6884723743826},
{0.636809541171,-0.2180591671089,0.02978174685039,1.004337123858},
{0.1809919784472,-0.06956154418485,0.02762417988598,0.06641666661261},
{0.1269936927521,0.01893110233062,0.3585243818219,0.02991008558262},
{0.08195706010691,0.1464766537135,0.3257404780987,-0.2316226688241},
{-0.5855320626211,-0.4856347807971,-0.9757008103831,0.01912567713851},
{0.08452411613817,-0.1287772774889,0.07096547513592,0.1546852031869},
{0.3408268175831,0.4910978375926,0.5969039469652,-0.7194403794957},
{-0.01133577208946,0.2181647725648,0.1609760147097,-0.04718938324113},
{-1.052457707266,0.7156508351976,-0.04891642957427,-1.822565326785},
{-0.7501745620756,0.2527015743537,-0.2439886529823,-1.080775805373},
{-0.1297865116083,0.04271074264203,-0.07557516560989,-0.05727388557117},
{-0.1092600450761,-0.3897283042158,-0.5550162922181,0.6395730539109},
{-0.07765962327571,-0.4001235910378,-0.4010956687615,0.3427384001557},
{0.9045601282269,-1.231706538743,1.089513574788,-0.138549655908},
{-0.01239123406245,0.0168726915108,-0.01492484283645,0.001897940435307},
{0.1255274531465,-0.529879863224,-0.6042539893949,0.7142785625833},
{-0.01720162991346,0.2499067533976,0.4473203474263,-0.6568723691021},
{0.5430509141228,-0.1883852958437,0.03276411591412,0.8850215575513},
{0.1445754032158,0.004578512695717,0.08512889418243,0.002670378436301},
{0.1093577414579,0.04997411342211,0.3179248352805,-0.03577745659609},
{0.07956068545374,0.1285819968752,0.2738012523311,-0.1944281415535},
{-0.4321362289351,-0.4250798311972,-0.7939605167998,0.1053186538123},
{0.05238259133412,-0.08666790578022,0.07230433290985,0.09928378434301},
{0.2887818236751,0.4149511205774,0.5490844668278,-0.4804731260642},
{0.01488954462627,0.1444492451627,0.112587553716,-0.02703272024904},
{-0.8408501313384,0.5796843920082,-0.0511042136946,-1.475901242552},
{-0.6311415102638,0.1960071056053,-0.1989102274842,-0.9451829579029},
{-0.1046356864405,-0.08793102336078,-0.1764918410368,0.0637899487072},
{-0.08252434107006,-0.3296385382282,-0.4421772436622,0.5598511073474},
{0.0336490964646,-4.317358317528,-2.128537174034,-6.750631274656},
{-0.6409154363619,2.486942242921,1.611061963725,-4.006801255338},
{-0.1058479541231,1.629798668983,0.9100838803331,-2.402777961074},
{6.027132657333,-0.9745859005598,10.6104137182,-1.751150815718},
{6.464688488264,-17.71711878102,-12.2532297499,18.60413863046},
{0,0,0,0},
{0,0,0,0},
{2.954657970224,-3.941229027428,1.872108722774,0.5819829910808},
{0.3666272682259,-0.5858837667751,-0.1898336945567,1.206954391345},
{-0.4182489200499,-1.367247053954,-1.557604761732,1.354038243769},
{-3.725080798107,16.94881705695,10.37459725288,-16.58831778583},
{-1.311649493743,4.904425791548,3.272022990686,-6.302871428617},
{0,0,0,0},
{0,0,0,0},
{-0.01452080748568,-0.01214239506305,-0.02977454458848,0.009155654957283},
{-0.06126695394349,0.1356589733803,0.05404262049885,-0.1817777400768},
{0.006536228389542,0.06722514493957,-0.0005111188328115,-0.06119572699003},
{0.2630929764809,-1.02771933878,-0.734190735038,1.194824982042},
{0.4308574477834,-0.9725425563762,-0.5750473050911,1.401914229949},
{0,0,0,0},
{0,0,0,0},
{-4.724065057687,5.286197055266,-3.170191239057,-7.151746612449},
{0.2876504915918,1.161323738189,1.203569145992,-0.9875955975882},
{0.2028395364526,0.7594140490603,1.13939761169,-1.149569926527},
{0.5156321935711,4.398712290951,6.51228076352,-3.25231288752},
{-1.097635916217,6.323953785121,4.968854960358,-8.773337158256},
{0,0,0,0},
{0,0,0,0},
{0.7050951850421,-3.230935526609,-0.8199576829208,4.304413768635},
{0.01096187431622,0.2744579095576,0.3693392149165,-0.205272694323},
{-0.04015583768495,0.7451855887167,0.5566132894818,-1.097028284688},
{-1.311649493737,4.904425791533,3.272022990692,-6.302871428632},
{0.4305307295816,1.667617473845,2.844275787587,-1.163384231996},
{0,0,0,0},
{0,0,0,0},
{0.0005340538442761,0.00361255568322,0.01892327236514,-0.01332270006484},
{0.02116762550476,0.05062170162621,0.03961514738361,-0.04730568251812},
{0.02217338234445,-0.05250989016732,0.006181519363119,0.07479543059643},
{0.1973724933298,-0.3495466629784,-0.01353872624232,0.5966133881264},
{-0.1650573207638,0.1353461791942,-0.1952784895789,-0.4139134868336},
{0,0,0,0},
{0,0,0,0},
{-0.001551021783987,0.0009649549349019,0.0009003865296482,0.0002759286153837},
{0.02035606962751,-0.03894262407285,-0.01097757608218,0.0498188909694},
{-0.01685240948259,-0.02440947742353,-0.00444760036566,-0.01736012892904},
{0.04046970237974,-0.01535511532733,-0.01190519257579,-0.01442953811347},
{0.03009244320741,0.1676950066542,0.2855332657669,-0.1202400747353},
{0,0,0,0},
{0,0,0,0},
{-0.7145544108717,0.3371234933158,0.25057456759,-0.8529611004707},
{0.2796122698674,-0.009443571357105,0.5024186472726,0.3436797262411},
{-0.5624508876131,-0.6869514646188,-0.96396596621,0.2558707741413},
{4.003722391667,3.101874125224,7.657638831606,-0.855870822639},
{-0.7205201866034,-0.3127049184266,-0.4335972909148,0.2504546883728},
{0,0,0,0},
{0,0,0,0},
{0.00910475859607,-0.2571957062095,-0.4093543676225,0.292170407328},
{-0.3398520293846,0.255696645995,-0.08913578100674,-0.8041561557329},
{0.4029813451624,-0.4382710436153,-0.09174463839206,1.043206826553},
{-2.410354896662,-0.03872781801335,-2.073561079938,-1.465344297862},
{0.2190913308321,-0.4019745041135,-0.5826242926684,-0.06947792015955},
{0,0,0,0},
{0,0,0,0},
{0.0170267572706,0.2875439095917,-0.1205316558983,-0.07991637641148},
{-0.07243781600095,-0.08525689329905,-0.280906482909,0.1840760547519},
{-0.009450763113102,-0.1672557315451,0.02856478370768,0.2047998280096},
{-0.3098967840394,0.2671792904722,-0.1094828810993,1.094631320732},
{0.01329378315548,-1.524094660934,-2.172202369683,2.51409547859},
{0,0,0,0},
{0,0,0,0},
{0.0001008152737505,0.0004918798383878,0.001592660982342,-0.0004881954059958},
{-0.00629157666924,0.01314067949037,-0.0049835906995,-0.02597097350071},
{-0.008013715764262,0.05482708691865,0.04007875880974,-0.06739647427012},
{-0.0384873959227,0.07633051576824,0.02463884769979,-0.1513189279315},
{-0.01008523372133,0.07890035013888,0.04216183933985,-0.1495567019574},
{0,0,0,0},
{0,0,0,0},
{0.001443591524183,0.002044186074558,0.003599369933133,-4.672134848649e-05},
{-0.005238431642984,0.004027776771212,0.007863708332215,-0.008380822049787},
{-0.009187875007012,-0.02717313548173,-0.01858742614625,0.01896179929362},
{0.0212089090288,-0.1207203946823,-0.09371730922645,0.1552666033703},
{-0.00636116164945,-0.1100779944904,-0.06164473231173,0.1375734327988},
{0,0,0,0},
{0,0,0,0},
{-0.001177719328029,-0.0006420267165782,-0.001011447739388,0.000667392297991},
{0.001421911394925,0.001398486937557,-0.006643710860295,0.001444130402033},
{0.0008974423833897,0.00298771713739,5.881717775885e-05,0.007760566907581},
{-0.05003101519232,0.1037325096532,0.09000878095447,-0.1872638430032},
{-0.006450248899799,0.01418733274941,0.02915411432481,-0.0164598650819},
{0,0,0,0},
{0,0,0,0},
{0.03836894468645,0.04874837716641,0.2578187214836,0.00929418737241},
{-0.1133764219191,0.1655314618765,0.1172583974988,-0.385815406875},
{-0.2380833111947,-0.4961217089996,-0.4232848999589,0.1914055154405},
{1.18965609728,0.7798632673489,0.5931913677544,0.4843411767394},
{0.1239225194182,0.525156027782,0.4244213380197,-0.8045572606435},
{0,0,0,0},
{0,0,0,0},
{-0.09751930177241,-1.133643740994,-1.300035115804,1.377239389026},
{-0.05201794843709,-0.2316065221261,-0.3052574416654,0.2244736814954},
{0.001999411762017,0.1979893997559,-0.04738326051225,-0.299148011504},
{-2.274761553129,0.5923403694735,-1.155783337312,-1.426214439033},
{0.06376667800143,0.7394443482453,0.1265928818467,-1.060567627639},
{0,0,0,0},
{0,0,0,0},
{0.08922534459017,-0.009166968863239,0.09083727459933,0.1684644940935},
{0.07779226412306,-0.1883505046548,-0.02266183057588,0.1061837937116},
{0.07781531606052,0.1133025050939,0.04797025939049,-0.03668112445672},
{-0.6856128634155,0.6652418725305,0.5032173046406,-1.012322175165},
{-0.7292516811594,1.085874806275,0.5891207972492,-1.724431915671},
{0,0,0,0},
{0,0,0,0},
{-0.17694414262,-0.02808020366359,0.2164580274091,-0.1279417960815},
{0.10033269028,-0.1006820319382,0.1123573570525,0.1712003300913},
{-0.0496102946276,-0.246105170638,-0.1273648130886,0.1720578839888},
{-0.3986621455341,0.6348731206536,0.6809374624959,-0.7141100554246},
{-0.6993038938034,0.1186841320475,-0.2476587917849,-1.051568715206},
{0,0,0,0},
{0,0,0,0},
{0.1654626452502,-0.4905234128056,-0.6429147715302,0.772358778413},
{-0.0263496445244,0.05464011798638,0.02874336271753,-0.08936994908016},
{-0.07929745406451,-0.5335861519286,-0.2855461732374,0.3835793301037},
{0.6988053800411,-1.03484111038,-0.3069021091099,2.214358311044},
{0.09090785408117,-1.499021422272,-1.233368384024,1.524667076335},
{0,0,0,0},
{0,0,0,0},
{0.06156428288816,0.03917493305883,0.0477422411624,0.1145149063543},
{-0.1554686036798,-0.1677683809048,-0.3435227140813,0.1593869769393},
{0.008634637657212,-0.0436057020278,0.02569628756073,0.08673134441834},
{0.2599014014049,-0.485781309576,-0.1150975974469,0.9606553650123},
{0.2947100090281,-0.3668935557089,-0.1357067438369,0.5800971781053},
{0,0,0,0},
{0,0,0,0},
{0.09679175780128,-0.2482694707177,-0.3622902939389,0.5067150478209},
{0.01534678381869,-0.005724079974007,-0.08069627222923,-0.09680842435655},
{-0.0009175369292393,-0.1864814572533,-0.01218225264117,0.2529670659618},
{0.2120256904107,-0.9828474394525,-0.7223885669149,1.774877573726},
{-0.07000019582122,-1.027697259359,-0.5483108479936,1.273740997505},
{0,0,0,0},
{0,0,0,0},
{0.05260125463633,-0.05587053771227,-0.05300460197828,0.08038457160388},
{0.01874069237864,0.06235454210716,-0.1162160941181,0.05767570619753},
{-0.003765228830742,-0.09138397689706,-0.03484204410179,0.1304647497075},
{0.01912339143487,-0.2902757517127,0.009560213469477,0.3293331779281},
{1.033094316689,-0.4523797120423,0.1354552732197,0.9036132883513},
{0,0,0,0},
{0,0,0,0},
{-0.01134629272452,-0.08855718902061,-0.03862935996034,0.1230922953586},
{0.002879078906698,0.0621140388448,0.01208895024144,-0.1143042720639},
{-0.01134629272452,-0.08855718902062,-0.03862935996031,0.1230922953586},
{0.3666272682259,-0.5858837667749,-0.1898336945562,1.206954391345},
{0.01096187431612,0.274457909558,0.369339214916,-0.2052726943226},
{0,0,0,0},
{0,0,0,0},
{0.0002214220294543,-0.0009368391642224,0.0001745433438195,0.001016121094509},
{0.001895674297697,0.008985067159164,0.005662967998294,-0.01170182412163},
{-0.007912789421986,-0.007126069329561,-0.00279775488841,-0.000934220388492},
{-0.00643563679629,-0.03470120748026,0.007486561047864,0.002387216646689},
{-0.005733075839616,-0.05543907681118,-0.03941912793857,0.1126619900502},
{0,0,0,0},
{0,0,0,0},
{0.000359005399578,0.000764700639226,0.000994904736727,-0.0006525312661812},
{-0.001619702268279,0.01874714669756,0.01633453700617,-0.01738815555463},
{-0.003111580342634,0.004298965304241,-0.009149657913429,-0.004981155935477},
{0.03658854327651,0.004875291559056,0.04130997660061,0.0145309955172},
{0.006897839512936,0.1150165495081,0.08835790888831,-0.1262180849675},
{0,0,0,0},
{0,0,0,0},
{-0.008818121818056,-0.06437596448669,-0.05806664999893,0.03887325448732},
{-0.1651336356572,-0.1142879214199,-0.008713268824497,-0.03636538536616},
{0.02110841861597,0.06422373583108,-0.008008353542264,-0.08300362142502},
{-0.03944172589171,0.2792383868129,-0.2572870710788,-0.17908696104},
{-0.6582561556271,0.1564539468331,-0.2504673803194,-0.4634006977693},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0,0,0,0},
{0.1095482149209,0.0290134657114,0.2211640630266,0.01561224249302}}};
static double g_bridge[12];

API void tune(const double*k){memcpy(g_bridge,k,sizeof(g_bridge));}

static double prediction(double*a,const double*o,const double*u){
    double x[66],f[392],y[4]={0};
    for(int i=0;i<51;i++)x[i]=o[i];
    for(int i=0;i<14;i++)x[51+i]=(double)(float)u[i];
    x[65]=1.;
    look_features(a+64,x,f);
    int regime=o[48]<.03?2:(fabs(o[50])>.6);
    for(int i=0;i<392;i++)
        for(int j=0;j<4;j++)y[j]+=excursion[regime][i][j]*f[i];
    a[29]=y[0];a[30]=y[1];a[31]=y[3];
    return y[2];
}

/* Current and recent changes in sole geometry, angular velocity and tracking
   residuals, mirrored between sides. h has 72 private scalars. */
#define DIM_C 33
#define PAR_C (1+DIM_C+DIM_C*(DIM_C+1)/2)
static void touch_c(double*h,const double*o,double*f){
    FootB l=foot_b(o,0), r=foot_b(o,1);
    double hi=l.down>r.down?l.down:r.down;
    double z[DIM_C]={
      (hi-120.)*.1, (l.down-r.down)*.1,
      2.*(l.toe+r.toe), 2.*(l.toe-r.toe),
      (l.edge+r.edge)*6.,(l.edge-r.edge)*6.,
      (l.reach-r.reach)*.03,(l.reach+r.reach)*.03,
      o[0],o[1],o[2],o[3]*10.,o[4]*10.,
      (o[21]+o[30])*.2,(o[22]+o[31])*.2,(o[23]+o[32])*.2,
      (o[24]+o[33])*.2,(o[22]-o[31])*.2,(o[23]-o[32])*.2,(o[24]-o[33])*.2,
      (o[37]+o[46]-o[9]-o[18])*4.,(o[38]+o[47]-o[10]-o[19])*4.,
      (o[37]-o[46]-o[9]+o[18])*4.,(o[38]-o[47]-o[10]+o[19])*4.,
      o[48]*4.,o[50],
      (hi-h[0])*.4,(l.down-r.down-h[1])*.36,
      (o[0]-h[2])*1.6,(o[1]-h[3])*1.6,(o[2]-h[4])*1.6,
      ((o[23]+o[32])-h[5])*.3,((o[24]+o[33])-h[6])*.3
    };
    h[0]=hi; h[1]=l.down-r.down; h[2]=o[0];h[3]=o[1];h[4]=o[2];
    h[5]=o[23]+o[32];h[6]=o[24]+o[33];
    int n=0;
    for(int i=0;i<DIM_C;i++)z[i]=clip1(z[i],3.);
    for(int i=0;i<DIM_C;i++)f[n++]=z[i];
    for(int i=0;i<DIM_C;i++)for(int j=0;j<=i;j++)f[n++]=z[i]*z[j];
    f[n]=1.;
}
static const double signature_c[PAR_C]={-0.7846751408683,0.150962425454,0.93390795429,-0.2976873753815,-0.1807677910454,0.3206652386367,-0.09309366807458,0.7812999582888,0.04338253415509,0.08466489277181,-0.02326092096962,-0.1687605338469,-0.3133911943875,-0.04049142026964,0.08879425661855,0.5647278098995,-0.1831490621334,0.4568438749366,-0.2809687714932,-0.6470874388608,0.0640723071612,-0.2175720405605,0.1583951397086,-0.0814599296536,0.1507738897922,0.02675839744103,0.5871233935725,0.08015101524404,-0.2841247575043,-0.1226014214963,-0.02926184844522,-0.03740129465164,0.02118777770859,0.1888109796229,0.009258394844329,-0.03342391182412,-0.03978991407903,0.04324365331902,-0.2966389271094,-0.07948896597573,-0.5896471456597,0.4043677368397,-0.323943337231,0.5989701839664,-0.1037214981609,-0.3662968180734,0.120014855998,-0.150345862479,0.06889921912871,0.1307775497974,-0.2727621269354,-0.2775433353559,-0.2102197171798,0.02795351831459,-0.0281013041491,-0.3465650638253,0.3455563457995,-0.3690596000206,-0.04119292446992,-0.4015614415117,-0.03623951867188,0.2898870331012,-0.2651027329299,-0.1154267547321,0.8682195692824,-0.1106190766186,0.01749144350411,0.5972462904853,-0.06466365066312,-0.2153700548133,0.6986770901487,-0.07699764397773,0.5238462971563,0.06035655511502,-0.7618105892077,0.2674310177979,0.04481881102513,-0.1967982421952,-0.05880249930769,-0.08873563740883,-0.2331792930835,-0.02627615807935,0.007709880624832,0.04118968340088,0.05785755424934,-0.1940356869637,0.1044094036307,0.1042062240613,0.02335206369098,-0.07718221885013,-0.03451910733426,0.1021628453757,-0.02747861402819,0.1402906187714,0.04538079876008,0.04318271338804,-0.1318109694576,0.05199680218805,0.04952978416855,-0.03600712829348,-0.2073492969134,0.3898799042324,0.2951261025931,0.2588142934006,0.2700820667544,0.1889787296796,0.04581486777675,-0.06344142994195,-0.05461305155485,0.0639958870985,-0.1046166404007,0.007028613410761,0.04456408243177,0.4678804171283,0.9092746952576,0.2791298711835,-0.2263411603504,0.6738675754667,0.3735597504916,0.7667833576516,0.2876300198151,-0.1396780894432,-0.1058095414576,0.1428263311614,0.2900407556616,1.158811669777,-0.3162781707738,-1.537717853874,0.007946724226016,-0.4292044484715,-1.137880672879,-0.3019496812753,-0.6204785695541,-0.01750160947143,0.02228409847653,0.3585867725943,-0.2701793010162,0.2816629444632,-0.1111739511567,0.03726435979869,-0.2074566227748,0.08097616700667,-0.02469529214483,-0.1222716955519,0.1304613430093,-0.2022891442309,-0.1562546320916,-0.02168342518851,-0.001309094249935,0.1211837917347,0.1452333808186,-0.5344232158078,0.08718661699012,0.1265696073595,-0.1790460577734,-0.4157359814297,-0.1479499533638,-0.2737214855656,0.2144895655026,-0.3151314793357,-0.281781576495,-0.08129773581924,0.03961819368692,0.0858470912314,0.005408582102301,-0.06128329373878,0.01083636097376,0.1266079938395,-0.05750040708844,-0.243794533988,-0.1125244137632,-0.1076144792651,-0.5041840668815,0.05578994386585,0.1347933432429,-0.3396462639529,-0.4357795389443,0.08976397592375,-0.06729469910971,-0.03217222040504,-0.2865065440552,0.6806381532958,0.8235770188917,-0.138354246566,0.1155414617967,0.1940488321971,-0.1540709629847,-0.2080318905894,-0.3426673929029,0.4720185047315,-0.1617910475336,0.3376018636713,0.1990185548231,-0.426671558102,0.06921806858325,-0.08082632052395,0.05119893551407,0.09829890463665,-0.1740129819464,-0.01894917437161,-0.09199738700639,0.1843749899392,-0.1935625061811,-0.006411881822043,-0.5179560903702,0.1622013830601,0.4336822548912,-0.154929492127,0.2337134296696,0.1339440344848,0.02238575429473,-0.1364154951596,-0.05822620361861,-0.3904862449485,0.02304894551354,-0.4424187091422,-0.10823129828,0.151709731985,0.1194552633031,0.137663882149,-0.05068815116296,-0.1794353947557,-0.08591434555765,-0.7992077432956,0.2048192524028,-0.3464316183831,0.1648713806274,0.3167050000523,-0.006424138167709,0.03254651492898,-0.6239320216684,-0.0810510745391,-0.4726382578902,-0.03627969972017,-0.6912243794212,-0.08513342013835,0.0889027197334,-0.1666878180007,0.3378195612432,-0.09681267985403,-0.5183484834725,-0.4837814769399,-0.1945300939146,0.1169028564967,0.05400371583749,0.09775213553183,-0.04800822562629,-0.02142704973359,0.09761151334962,-0.0030434420612,0.04576650860977,-0.1091771870118,0.04269006420499,0.03005961059921,-0.06288619239171,-0.1429764683255,-0.06430202659768,0.02097831104904,-0.005062532942924,-0.08030976688196,-0.0535135377313,0.03829221287229,-0.003875369109532,0.02778537844443,-0.02555683146483,0.05547993320311,0.1606949203799,-0.1560007935852,0.1045807009538,0.02826801148998,-0.004276424276144,0.09690526294313,0.1733622895471,-0.0270910770819,-0.07497781383624,-0.06458452233789,-0.1340068319767,-0.223919313191,5.898915853758e-05,-0.004081309700801,1.684310166006e-05,-0.06591921711582,0.004343306969371,-0.06316747809252,-0.02049833171881,-0.01573474468081,0.2391917356414,-0.006710424378025,-0.05084739487901,0.0512198161595,-0.04338944072418,0.1182323689732,0.0187911376397,0.2001998633744,0.006629115308751,0.1264228407834,-0.04625557524333,-0.02242479491434,-0.0565143229674,0.1501178100459,-0.0315978023541,-0.07960283657386,-0.05587999721614,0.1045462448324,-0.1706286650449,0.07229877395368,0.01848910722,0.008752596965424,0.007792008606702,0.2010403176279,0.02502470997205,-0.06195756764036,0.2019178874505,0.04256327664575,0.1132517189842,0.1204739271868,0.1680476340694,0.03905819241516,0.0539693087892,-0.0421204574887,0.1613590642645,-0.07003359546688,0.0473634463212,-0.1681709926958,-0.04456505396224,-0.1017739395793,-0.01916998313407,0.02400292541566,0.1350022557973,0.03913529613151,0.07120999085487,0.008899954947616,-0.02197919567876,0.146704404208,-0.06224797688674,-0.1961302904807,0.2378130037351,-0.01727019106332,-0.07682088143901,0.08102136026739,-0.06193793295156,-0.1592027548536,0.02351322725739,0.04022843009566,-0.07470266770485,0.1605340961272,-0.1902039078147,-0.06093982283338,-0.2019252630862,-0.05731800609913,0.0133242543488,-0.07273687060273,-0.02059065222434,0.08616946028026,-0.03508654412056,0.04639841348532,-0.01370199090275,-0.01909763349408,-0.03577076400218,-0.009631945067781,-0.07817711694524,-0.03215734015287,0.02931082337554,0.01245464542631,-0.01787214393516,-0.1185646921352,0.085080211233,-0.07869756075199,-0.1032762152375,-0.01023894543124,0.1771400513096,-0.005641791765502,-0.0399311400471,-0.004539813991997,-0.06609307779515,0.03932673053685,-0.05788389629948,0.04133647420559,-0.02751645482281,0.06067803223949,0.05326104933993,0.03881252213319,-0.07267021463065,0.06442863559175,0.3721672519432,0.02835404411334,0.03046888834311,-0.2001627935951,-0.4105064659023,-0.1231381257302,-0.1717170755912,-0.04233771848956,0.1182522843974,-0.05175876237008,-0.02253829711182,-0.004802165785384,0.06253781401363,-0.1264441508311,-0.02642567446532,0.01947392266256,0.06944172935339,-0.06576017826184,0.1438873231434,0.09089759088506,-0.05770849869274,-0.0389778051641,-0.06304329580754,-0.06321039937501,-0.09647816383977,-0.001759567974652,-0.03892208649928,0.1742286226839,0.1595308446848,0.112360576022,-0.1296792447538,-0.05213670482364,0.04470291540286,-0.149555389361,0.04777554613425,-0.1807333634142,0.09963011772962,-0.01807498565108,-0.04658859827507,-0.1069167133951,0.1191930873951,-0.06813217261377,0.1071027293741,0.09438580149543,-0.0420788226073,-0.01086660405025,0.05082104795291,-0.03235678847044,-0.003754776588841,-0.03231610260967,-0.02756236161069,-0.04571422236869,0.01530074778075,-0.01429463564069,-0.05715148231342,-0.2062960361554,-0.2748607334624,-0.2253282872272,-0.7446267858862,0.1056929326206,0.2967472794802,-0.3988830487801,-0.3046563196961,0.103586702535,-0.0712216804584,0.07631850199746,0.1217957624828,-0.2691769485123,-0.1703349788251,0.03619211188407,-0.1850272771199,-0.168313461645,-0.01758991901278,0.02048684601436,0.09700440197719,0.1021633001419,-0.094771077641,-0.03641849135683,-0.06386249853031,0.05105639054802,-0.1267890659882,0.0654938030288,0.1801665420561,-0.1137385435036,-0.1711626865293,-0.06714636457186,0.4703807324365,0.5050801244379,0.08949163142901,0.08691399049353,0.3989273181716,0.3788165864441,-0.1488836892955,-0.06442754188328,-0.00381187084901,-0.1115405981621,-0.03732824498865,0.03435644497752,0.02324199753129,-0.02780937293298,-0.1321489564939,-0.1206437415758,0.3389245855749,-0.04102567158686,0.0743255537874,0.04433402356732,-0.07758626569195,0.03499864798117,0.06602078232292,0.02944716270753,0.03785280956294,-0.03997866915045,0.02406913044982,-0.09089392060863,-0.09187504091066,-0.03116288339637,0.1785001793478,0.2864042035321,0.0864449337004,-0.1788991403536,0.3008549856771,0.1731422259919,0.02994225868957,-0.0343456052658,-0.007704421179522,-0.03488022100085,0.1655791796101,-0.2020248353894,0.03201165243059,-0.04517395960672,-0.07098004654214,-0.01993077912814,-0.0451968568543,-0.1014112535727,0.02950567641887,0.06907225335076,0.02039435871137,0.007060804097499,-0.03072142702883,0.01016886605254,-0.01182630046013,0.07557719559078,0.009308020977555,0.01182646936859,-0.01236089193182,0.3262335986814,-0.1887436322271,0.07284659996062,0.3485920562256,0.01257241908276,-0.3462868705954,0.346094154542,0.1750508590887,0.4750765413558,0.1726574836127,-0.04434811722577,-0.08350870004224,0.5733948621565,0.5931474498021,-0.3315587200441,0.05439380015519,-0.02376337811014,0.03592663561177,-0.06496152316961,0.05802337455711,0.005559500560611,-0.06296241137065,0.05502563741134,-0.02281382243656,0.07910607422838,-0.08896518160705,-0.06759289961657,-0.05538253159499,-0.1765465807725,-0.03468910051639,0.1512651630163,0.03153974506582,0.05830127844105,0.04281629538002,0.1235543717078,0.2474405549132,0.006998124303668,-0.03736647764866,0.2548560646936,0.2586411347577,0.03194343431169,0.1206285558327,0.1160810508422,0.09996053053912,0.01690427452045,0.4906207263996,0.3096524902513,0.1432853027453,0.02099707511445,0.02682026142654,0.07269334575813,0.1119315830936,-0.047691860888,-0.04245569278255,0.0388654596459,-0.009668255729657,0.1107958134395,-0.1204731611601,-0.02633570164822,-0.02917076130004,0.1700228258694,0.05933943784017,-0.1034369846002,-0.1501829529773,0.04224244386285,0.9053187006813};

static double read_signature(double*a,const double*o){
    double b[PAR_C],sum=0.;
    touch_c(a+194,o,b);
    for(int i=0;i<PAR_C;i++)sum+=signature_c[i]*b[i];
    /* Clip extreme residuals. Over 420 ms of calls. */
    sum=bound(sum,-.7,1.5);
    int j=(int)a[38];
    a[39]+=(sum-a[40+j])/21.;
    a[40+j]=sum;
    a[38]=j==20?0.:j+1;
    a[61]=.93*a[61]+.07*a[39];
    return a[39];
}
static int eligible(double*a,const double*o){
    if(o[48]>.055)a[32]=125.;
    else if(o[48]<-.02 || fabs(o[49])>.02 || fabs(o[50])>.06)a[32]=0.;
    else if(a[32]>0.)a[32]-=1.;
    return a[32]>0.;
}

/* F04. Distinguish rising instability from a late, high-speed pitch event.
   A new corrective manoeuvre must begin while moving; one already in
   progress may continue through settling. Insufficient confidence keeps the
   original command unchanged, and we reassess after the next stable phase. */

static int update(double*a,const double*o,double pred){
    const double*k=g_bridge;
    int mode=(int)k[11];
    int moving=o[48]>.055;
    int idle=fabs(o[48])<.02&&fabs(o[49])<.02&&fabs(o[50])<.06;
    int turning=fabs(o[50])>.65;
    if(moving){
        a[32]=bound(a[32]+1.,0.,75.);
        a[33]=0.;
    }else if(idle)a[33]+=1.;
    if((!moving&&!idle)||a[33]>83.)a[32]=0.;
    int window=a[32]>10. &&
        ((mode==0 && moving && !turning) ||
         (mode==1 && moving && turning) ||
         (mode==2 && idle && a[33]>1. && a[33]<63.));
    double radius=o[3]*o[3]+o[4]*o[4];
    a[25]+=.5*(pred-a[25]);
    a[26]+=.5*(a[29]-a[26]);
    a[27]+=.5*(a[30]-a[27]);
    a[28]+=.5*(a[31]-a[28]);
    if(radius>.022)a[35]=18.;
    else if(a[35]>0.)a[35]-=1.;
    int sign=mode==1?1:-1;
    double score=mode==1?a[26]:a[27];
    double evidence=.67*a[39]+.33*a[61];
    if(window && a[35]<=0. && a[25]>=k[0] && score>=k[10]
            && sign*o[3]>k[3] && sign*a[28]>.12
            && evidence>=k[1] && radius<k[5]*k[5] && fabs(o[1])<=k[9]){
        a[22]=k[6]+k[7];
    }
    if((!moving&&!idle) && a[22]>k[7])a[22]=k[7];
    a[0]=bound(a[22]/k[7],0.,1.);
    if(a[22]>0.)a[22]-=1.;
    return a[0]>0.;
}
API int adaptive(const double*p,double*s,const double*o,double*u){
    double *a=s+3800;
    const double*k=g_bridge;
    int ret=control(p,s,o,u);
    if(ret||s[0]!=NORMAL)return ret;
    a[19]+=1.;
    read_signature(a,o);
    if(!update(a,o,prediction(a,o,u)))return APPLIED;
    if(a[20]==0.)a[21]=a[19];
    a[20]+=1.;
    double v[61],b[14];
    memcpy(v,o,sizeof(v));
    

    if(o[48]>.055 && fabs(o[50])>.65 && k[11]==1.){
        double amount=bound(a[20]*.15,0.,1.)*bound((38.-a[20])*.07,0.,1.);
        v[50]=o[50]*(1.-k[2]*amount);
        v[49]=o[49]*(1.-k[2]*amount);
    }
    if(o[48]>.055 && k[11]==0.){
        double amount=bound(a[20]*.2,0.,1.)*bound((70.-a[20])*.04,0.,1.);
        v[48]=bound(o[48]*(1.-k[2]*amount),.055,o[48]);
        if(!s[590]&&fabs(o[50])<.06){
            v[50]=bound(.15-3.6*s[160]-.18*s[161]-3.2*s[168]-4.8*s[167],-.65,.65);
            v[49]=bound(.009-1.5*s[167]-.2*s[168],-.032,.032);
        }
    }
    if(!o[48] && k[11]==2. && k[2]!=0.){
        double weight=bound((12.-a[20])*.25,0.,1.);
        v[48]=k[2]*weight;
    }
    stance_b(v,b);
    for(int i=0;i<14;i++){
        double delta=k[4]*clip1(b[i]-u[i],k[8]);
        double z=u[i]+a[0]*delta;
        u[i]=o[34+i]+clip1(z-o[34+i],.39);
    }
    if(allocate(u))return lockout(s,10);
    inside(s,u,1.);
    return APPLIED;
}
