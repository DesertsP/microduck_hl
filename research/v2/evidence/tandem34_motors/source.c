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
0.014307129,0.082174587,0.0038234555,0.05466876,-0.038612775,-0.0024203607,0.007919723,-0.069586783,-0.058931163,0.020234365,0.042034976,0.0057828741,0.036838743,-0.020575334,
0.018564034,-0.003458349,0.0060295939,-0.047101957,0.12962722,-0.041836627,0.03691358,0.0065419348,-0.0086127308,-0.038791388,0.0055014519,-0.047104269,0.041175409,-0.11563894,
-0.025641699,-0.0048045679,0.03055323,-0.031598507,0.0036279492,-0.0026845187,-0.010671841,0.03619503,0.016108922,-0.02507812,-0.0043176756,0.028322724,-0.020307905,0.003267665,
-0.35047529,-0.23263288,0.36708461,-0.78373002,0.41718734,-0.34667321,0.029153995,-0.25280137,-0.15344689,-0.33283131,0.35295087,-0.059970372,1.240654,-0.99845651,
0.63078796,-0.50061266,-0.29205791,0.025809676,-0.23103449,0.20463657,0.37244892,0.67797749,0.16642657,0.29262421,-0.47694867,-0.31683231,0.26614195,-0.37319347,
-0.061345965,0.9272215,0.39223772,0.077027877,0.15479136,0.29439521,0.48968527,-0.4019869,-0.60824631,0.015681973,-0.2832608,0.39673677,-1.1323618,-0.78760817,
-0.15342055,-0.075688837,-0.11920608,0.31160237,0.0012573416,0.081418793,-0.0063254922,-0.23393587,-0.010608405,0.11215175,0.033750587,-0.056804645,0.049437439,0.26610081,
-0.11205742,-0.48169935,0.12859738,0.17871472,-0.14765222,0.083161393,0.052703854,-0.004460102,0.00098503762,-0.029280052,0.10472239,0.011859489,0.070160785,0.24351498,
-0.31012501,0.0025917913,0.2013016,-0.11448391,-0.2519251,-0.012497521,-0.094961294,-0.19547272,-0.017768431,-0.20471047,0.12068955,0.22157058,0.18663414,-0.1533285,
0.26553811,-0.05367239,-0.16042559,0.034326304,0.36615229,-0.065573629,0.10459156,0.21113291,0.10344095,0.15339994,-0.16149623,-0.31574924,0.12059592,-0.020213827,
-0.20615896,-0.016356417,-0.033494965,-0.0071185108,-0.54252186,-0.063788646,-0.10046468,-0.16359696,-0.071337321,-0.075667721,0.13519827,0.27685355,0.0051212125,0.093593635,
-0.11160772,-0.039788174,-0.23061885,0.27753768,-0.52008099,0.22560139,-0.18886353,-0.042044688,-0.0037126309,0.12756423,0.041717886,0.25286346,-0.30812353,0.48900793,
0.021734677,0.025147627,0.066109489,-0.06123053,0.22035117,-0.078158383,0.059810413,0.039897265,-0.0080319461,-0.044885817,-0.022573572,-0.11438933,0.24344429,-0.19819759,
-0.01600506,-0.00076785952,0.010534821,-0.049923055,-0.021159297,-0.0045341745,0.0045775716,0.17726019,0.027420241,-0.038217663,-0.028867239,0.038768242,-0.050123994,0.048937103,
0.011467923,-0.035984742,-0.089483572,-0.17810829,0.024721564,0.030897402,-0.046896576,0.13106269,-0.36104132,0.057774386,0.01190646,-0.17437823,-0.13621775,0.099782479,
0.049379679,0.047124655,0.0072954776,0.10332523,-0.0054020709,0.02591235,-0.060297545,-0.073096047,0.01114747,-0.060496324,-0.0053742623,-0.075196589,0.0847802,0.014488065,
-0.059888294,0.026976718,0.053680482,-0.041401577,0.086805879,0.021977455,-0.22569283,0.13109581,-0.0081375748,-0.10383045,-0.30841222,0.024425801,0.035176486,-0.11831436,
-0.10800597,0.03934218,0.083431762,-0.019994428,0.023679917,0.0013388783,-0.045038755,0.12806686,0.1369429,-0.15012628,-0.15779285,0.022710956,-0.29798039,-0.16946061,
0.089519246,-0.07803811,-0.28522229,0.075890087,-0.25754047,0.11949281,-0.09935251,-0.050266844,-0.01398606,0.17477242,0.0047929482,0.096199743,0.14358422,0.32359575,
-0.056207727,0.050591556,0.21329757,-0.0079859681,0.17381113,-0.007035878,0.13635646,0.086771021,0.07112359,-0.12054426,-0.10486281,-0.14859099,-0.047634941,-0.50920395,
-0.0045151988,-0.0014639538,-0.0070359798,0.0039403007,-0.0046579595,0.0019747286,0.0020431983,-0.0059869756,-0.0017979846,0.0047514674,-0.00095057809,0.0047385916,0.0024280026,0.0065468537,
-0.0084076012,-0.0023604945,0.00033409921,0.0062208659,-0.0076762807,-0.00097295938,0.0033230968,-0.0027582836,-0.012263666,0.002940787,0.011391286,0.0056092543,0.0059488655,0.0032126947,
0.00031497201,0.0016761673,0.006142924,0.0016030115,0.0044407452,-0.0031782016,-0.00017848908,0.0020663121,0.0033777423,-0.0085332671,-0.0023944592,0.0030346795,0.0024934714,-0.028177268,
-0.0040190405,0.007594388,-0.0046629076,-0.014110144,-0.005371287,0.0059063251,-0.0022270876,-0.0058134593,-0.0034035616,0.0073823687,0.00097760253,-0.00075433457,-0.0069442913,0.021020462,
-0.004215036,-0.00084108203,0.0042165418,0.003421875,-0.014080578,0.00510684,0.0051952299,0.0018275431,-0.00044406469,0.0026407823,-0.0035700793,-0.0031893225,0.0078779318,-0.0037994414,
-0.0035023706,-0.0026174649,-0.0044643299,0.017078099,-0.047603666,0.010322935,-0.0029758339,0.0015909331,-0.00067019999,0.011250801,0.00051507806,0.012511601,-0.011516833,0.032340736,
0.0020309419,-0.00061546009,0.0077003768,-0.0054936126,0.012565024,-0.00336482,-0.0048946139,0.0017968182,0.00018532744,-0.0028361079,0.0016292283,-0.0043939031,0.0042032952,-0.010277158,
-0.0048217496,0.0019806184,0.0072159344,-0.0074889771,0.0023709107,0.0017168128,-0.0029102867,0.0036404194,0.0030292481,-0.0069422832,-0.00066527195,0.004888136,-0.0084506958,0.0012665127,
0.0025853134,-0.0022704621,-0.0061942704,0.012966289,-0.0053397806,-6.7760975e-06,-0.0016919076,0.0033830453,-0.0030086495,-0.0021069216,-0.0013392653,0.0047651472,0.011253695,-0.0029338078,
0.011884449,0.003328969,0.0010220036,-0.0010235951,0.012138567,-0.0017478868,0.0072415682,-0.0020625604,0.0027552887,-0.0077733753,-0.0063618829,-0.0087982676,0.00092754131,-0.010853572,
0.0049937931,0.019745158,0.0027324668,0.01153538,-0.011380675,-0.0045937638,0.00010113218,-0.0048049866,-0.0018009463,0.0048717402,-0.008495538,0.0066362943,0.0085381619,-0.0061611912,
-0.0034384119,0.0017618427,0.0076740254,0.0062997218,-0.023734298,0.0068408031,-0.0038740444,-0.0021440215,-0.002099578,0.0012005568,0.00012107958,0.0050906451,0.0034504668,-0.0044407164,
0.0044337902,0.0042678234,0.006710159,-0.014935232,0.016605264,-0.0042252148,0.0018805384,-0.0013673823,-0.0051572451,-0.0056066506,0.0025121988,-0.010156277,-0.015834326,-0.0024991755,
0.0016018293,-0.00034173859,-0.0062543781,0.0033276059,-0.00073856667,0.0006017526,0.0033970818,-0.0022623732,-0.0027218253,-0.0024444829,-0.0015830926,0.0010110862,0.0015081718,-0.01876609,
0.26334224,-0.05117059,-0.03265286,-0.040504037,0.0102966,-0.14278406,0.034114213,-0.049555305,0.060565616,-0.01405333,0.068022765,0.022425657,-0.019985496,-0.065502532,
-0.10199694,-0.077104575,-0.11728654,-0.2615311,0.021583111,0.0097910593,0.11412647,0.059885298,-0.015443532,-0.07917308,-0.10311488,-0.16468692,-0.32898547,0.0039229552,
0.037560099,0.0070838975,0.12582791,0.10427983,-0.12487826,0.09865606,-0.081831604,-0.13332673,0.01278095,-0.028752697,-0.026088516,0.070709983,-0.002564237,-0.084549065,
0.011258969,0.078584516,0.16707844,0.21791592,0.26009368,-0.099987975,0.01047561,-0.001881949,0.035701697,-0.11528585,-0.075579575,0.042960047,0.1276354,0.05076611,
-0.0059889542,0.084514078,0.11627549,0.1349057,0.23016969,0.036070893,-0.010762499,0.086779395,0.045384904,-0.020371279,0.018200544,0.055978753,0.11647647,-0.010487641,
-0.097733293,0.027666763,0.053553737,0.093332544,0.049077401,0.19099419,0.035417104,-0.055946734,0.011399484,0.049015682,0.023655914,0.032351819,0.058727972,0.0016091513,
-0.021134236,-0.074690871,-0.051910575,-0.2487248,-0.075817609,0.12093196,0.30175262,-0.0062573129,0.016366045,0.038806473,0.031152834,0.00076054301,-0.23133624,0.037943755,
-0.078480801,0.027219963,0.081669152,0.024895524,0.042777278,-0.0099135363,0.0061178022,0.27172398,0.013314858,-0.04559124,-0.014427692,0.11738962,-0.086169304,-0.031741099,
-0.091318956,0.02027022,0.20046465,-0.26689079,0.093960691,0.098168918,-0.050158162,-0.013926654,0.38461495,-0.0084832408,0.071749116,0.010107078,-0.28224447,0.16183741,
-0.0904348,0.0049889348,0.14605009,-0.12822505,-0.1256264,0.14436379,-0.085448925,-0.044724509,0.065482151,0.26069719,0.042240687,0.10757429,-0.022501466,-0.033844335,
0.042923308,-0.11142943,-0.0080630665,-0.20828279,0.098923666,0.026043071,-0.049410916,0.027007281,0.020744351,-0.10083549,0.028912118,-0.1047432,-0.18090326,0.015172917,
-0.034755776,-0.041981552,0.22133987,0.10620374,-0.061430217,-0.089971081,0.12767823,-0.15836006,0.010297123,0.036877461,0.065031887,0.33408831,0.32419696,-0.21430086,
-0.058034129,-0.13270646,-0.0083440902,0.013656241,-0.025936935,0.057305,-0.0029384414,-0.022621288,0.00075105161,0.028034516,0.078823941,0.12309766,0.14916237,0.093512171,
0.076181779,-0.013700533,-0.13514596,-0.016938908,-0.041302587,-0.046806872,-0.019343382,0.06677238,-0.0026380823,-0.017509691,0.024231633,0.014836215,-0.076699063,0.21394124,
-0.64655752,0.01983909,0.38516503,0.61239535,-0.38712588,0.18432041,-0.2689881,0.1216315,-0.0031042864,0.1884934,-0.021285784,-0.078331917,0.53981566,0.60382885,
-0.16283404,-0.21539811,0.47323596,-1.2785238,-0.31698842,0.11904134,0.0037733904,-0.1993547,0.41107945,-0.67274268,-0.019715603,0.1290724,-0.14191192,-0.91942963,
0.026837683,-0.0018129338,-0.030454465,0.0032283528,-0.0093115725,0.022177972,0.010942481,-0.042013625,0.0096189778,0.013106092,-0.005598534,-0.047860424,0.060813262,-0.010764555,
-0.06850259,0.90551409,0.39835364,0.092764165,0.04291821,0.18376126,0.46981353,-0.42666711,-0.56689958,0.025081029,-0.22140481,0.45174487,-1.1194263,-0.71750533,
-0.001814691,0.011284734,-0.015176279,0.0051848781,0.0019132106,-0.0017968667,0.0038381393,0.010239187,-0.0023668935,0.0012300392,-0.012168977,0.0069611231,0.011743293,-0.0050952919,
-0.0084280881,-0.0037983579,0.0069800507,-0.01328055,0.0046383738,0.002085541,-0.0017446165,-0.0062025709,-0.0041168429,-2.3275822e-05,-0.0018746532,0.016825021,-0.019090467,0.006990527,
0.0027607065,-0.0028348045,-0.00047778825,-0.0057738273,0.0025529583,0.0054057814,-0.0063851939,0.0035721304,-6.4908641e-05,0.001484623,-0.0019232666,-0.00037894879,0.0029893664,2.7223206e-05,
-0.076332345,0.014179805,0.30751631,-0.081893513,0.033628274,-0.011561274,0.036218321,-0.20639542,-0.0096659574,-0.12857543,0.0077009242,0.31191332,-0.13422778,-0.029303278,
0.12483163,-0.020860787,-0.085258627,-0.16942482,-0.16313134,0.07420809,-0.075786278,-0.019218235,0.010653688,0.042762358,0.042674708,0.101883,0.13331437,0.08803943,
-0.27401132,-0.14417947,-0.40478756,0.47339449,-0.070159876,0.1631161,0.1540943,0.31725527,-0.2067843,0.33522699,-0.46470339,-0.49716612,0.032231035,-0.18182634,
-0.0063989923,-0.052043918,0.026131443,0.012351836,-0.040395655,0.0029429241,-0.028682822,-0.00043140814,0.0072376993,-0.0051445121,0.042357704,-0.028647037,0.098543143,0.038464751,
-0.059788041,-0.072419648,-0.058463005,0.011815026,-0.14872934,-0.052559769,-0.025680781,0.019894597,-0.040601619,0.073052266,0.12523663,-0.10207154,-0.052366423,-0.083104753,
-0.0062322717,-0.0097170087,0.10634716,-0.056533751,0.047178187,-0.029477752,0.019927998,-0.049320793,-0.016490416,-0.053923242,0.0083769491,0.035270718,0.010679431,-0.048360994,
0.021899468,-0.045447993,0.012895521,0.057241932,-0.013162122,0.0091253605,-0.011299436,0.027622342,0.010849639,-0.013997809,0.022615866,-0.0072643821,0.02089879,0.0015753267,
-0.0054233591,0.044969474,-0.076578155,-0.011625652,0.08641969,-0.044412169,0.022260994,-0.011060009,-0.026291909,-0.041009731,-0.06655121,0.018904803,-0.030449933,-0.058828096,
0.036840119,0.00050524893,-0.05629173,0.053053953,-0.0040686895,-0.00080703677,0.016676826,0.046464055,0.0089389436,0.01855007,-0.011102323,-0.084320815,0.04045178,0.020857039,
-0.037184482,-0.023130735,0.0074985853,-0.06685582,0.041070105,0.019251482,-0.024908165,-0.042903563,0.0092291968,0.01188583,0.011134717,0.0029744963,-0.039402865,-0.018407085,
0.013993389,0.012207018,0.0047450274,-0.012823141,-0.03124799,0.0024331477,-0.0061598163,0.019738985,-0.0058957116,0.0035470681,-0.027174826,-0.03618681,-0.010236306,0.0046240536,
-0.037789047,-0.027825536,0.056313503,0.0024711433,0.023591075,-0.015015904,0.003566414,-0.092303525,-0.0040247566,-0.0033611841,0.03200989,0.099612241,-0.0035145716,0.0085562799,
-0.021310771,-0.001056027,-0.029656204,-0.14789133,-0.0029594921,-0.010042623,0.023841009,-0.10222661,-0.0002290228,-0.0047660066,0.0056307472,-0.060492134,-0.11765407,-0.035068917,
0.084405363,-0.12354484,-0.017566049,0.018367445,-0.071469496,-0.053455905,-0.0044590509,0.03835229,0.034334801,0.072195704,-0.012894047,-0.051043534,0.081474712,0.03714565,
0.069676111,-0.027875522,-0.084100205,-0.024228608,0.0047925652,-0.012592465,0.015190421,0.018622779,-0.012570675,0.013233608,-0.052216506,-0.1306022,0.0042617028,-0.0097102201,
0.038362694,-0.016863985,0.016992746,0.01867532,-0.042171008,-0.0019671275,0.026192194,0.032142163,-0.0016908003,0.018080109,0.033191368,-0.050660327,-0.082133922,0.012182876,
0.057965034,-0.0036791532,-0.058412682,0.022899135,0.036925342,-0.01819865,0.027464716,-0.0086900995,-0.013901496,0.010478673,-0.057260187,0.025321681,0.072229071,-0.07173265,
0.0023700566,-0.00060717778,-0.0099108279,0.0010223031,0.0021723125,-0.0013963244,0.0009822525,0.0074870129,-0.001155628,1.2744122e-05,-0.0010436983,-0.0094947433,1.4646276e-05,0.0024233769,
-0.0064592451,0.010681133,0.0037641526,0.0011049184,-6.2563858e-05,0.00012192401,-0.0020186421,-0.0032924082,-0.0016806736,0.00051313279,-0.00033506523,0.006579508,0.00099399433,0.0031401926,
0.0018409016,-0.002443944,0.0033474449,-0.0025638044,0.005430903,0.0024161294,-0.00042112073,-0.00023938455,-0.00017749271,-0.00092710121,0.00073472104,0.0006390845,0.00093028487,-0.0022680769,
-0.00039107808,0.0014197323,-0.0025044307,0.0058214116,-0.0022582744,-0.00064395345,-0.00056672432,-0.00025639284,0.00043819571,0.0013647004,-0.00057363445,-0.0025068532,0.004179349,0.0037387259,
-3.3889513e-05,0.0010732491,0.00074375227,0.0037485509,0.0027419312,-0.00087304515,0.00035703891,-0.00039277866,0.00057573988,0.0016947042,-0.0015977229,-0.00076693308,0.0020097517,-1.7782622e-05,
-0.0032358595,-0.00078635929,-0.00057355454,0.0032783741,0.001118104,-0.001337318,0.0011087192,-0.00023357703,2.3597514e-05,-0.0017391348,0.00070314782,-3.0246131e-05,0.0012317122,0.0012839992,
0.00068250332,-0.0002665061,-0.0073312402,0.0012196615,0.0018618185,0.00082366805,0.0012977884,0.0020082033,-0.0010767185,-0.00048501422,-0.0013066047,0.0014682506,0.00070017762,0.0011491459,
0.00093031798,1.6014896e-05,0.0023004718,-0.002326333,0.0006468462,0.0011782989,-0.0020207209,-0.0018331319,2.9651841e-05,-0.00032463114,0.0008399491,-0.0034642393,0.00088828281,0.001212181,
0.0021428737,-0.0063839434,-0.0070545252,0.0020339771,-0.0017142762,-0.0012535568,9.3161696e-05,0.003847303,-0.00048508441,0.0031354177,-0.0012280843,0.0015849719,0.00044119193,0.0012331059,
-7.0187894e-05,0.001745061,0.0042485257,-0.0018416071,-0.00076276325,-0.0019914184,0.0010548295,-0.0040398387,-0.00086242817,-0.0035581558,-0.0035834532,0.0051997593,-0.0050509486,-0.0018188253,
0.00040764118,-0.0060524619,-0.012948765,-0.013367271,-0.00022540443,0.002006914,0.00023576339,0.0064303507,-0.00039517069,0.0022715938,-0.0073950415,-0.0056431205,-0.0067902165,-0.0010197242,
0.0021844116,-0.0018468982,-0.002903481,0.00040704391,0.0041450182,-0.0011818373,-0.00057137608,0.0022230614,0.00046215301,-0.0012124832,0.0024141513,-0.0035496739,0.0046859978,-0.0051419592,
-0.003170317,-0.00052426563,0.0018744376,-0.0031012399,-0.00193961,0.0016193954,-0.00088054188,-0.00088982529,0.00043891909,-1.3411891e-05,-0.00085653219,0.007790291,0.00042242171,0.0057685982,
-0.0020867718,-0.00083700759,0.0043394442,-0.001872902,0.00054469721,0.0012402866,0.00072794647,-0.00060476545,0.0010838051,-0.00033975465,0.0032831993,-0.0018352459,-0.001877689,-0.0030817911,
-0.0031562344,0.030871335,0.060342451,0.10162266,0.0039511396,0.025147364,-0.01124947,-0.0027344304,-0.0040467939,0.023650509,-0.022431524,0.056814576,-0.022351456,0.020784261,
-0.0057291651,-0.057345211,-0.007663281,0.028107284,0.021973402,-0.020935851,0.0054858014,0.018476139,-0.0063660093,0.053159537,0.028541194,-0.041327296,0.016225328,0.018411984,
0.03380357,-0.01683295,-0.025682771,0.016088483,-0.033844731,-0.0098649086,0.039946315,0.018840662,-0.001494037,0.023684552,-0.014641295,-0.068535323,-0.04193988,-0.023709062,
0.0019767265,-0.018154227,0.010043959,-0.037929353,0.0086767174,-0.0058273166,0.0047005103,-0.00778945,0.0048405181,-0.014326001,-0.0058498741,0.0020799238,-0.031566019,-0.021251185,
-0.0069740164,-0.054855233,-0.026691288,-0.059805547,0.0094669645,-0.0012011131,-0.010676656,0.014523038,-0.0083364817,-0.014493066,0.034194904,-0.033216762,0.0041233198,-0.030451087,
-0.018627764,0.028529482,-0.0077219835,-0.052655834,0.043921563,-0.0065888282,-0.02044927,-0.03745125,-0.020870477,0.0010021346,0.0054427901,0.007810374,-0.068481253,0.045924141,
-0.028546728,0.024497989,0.031266518,-0.050090208,-0.015341654,0.0032716089,-0.0005187219,0.056672641,-0.0074661191,0.0061035438,0.0020060866,0.013452986,-0.017750841,-0.034303347,
-0.051334885,-0.0060556626,-0.006325273,0.022338707,-0.041258111,0.020703682,-0.01949162,-0.03546172,0.016814386,0.0055489101,0.035568115,0.019586225,0.029721393,0.042180335,
-0.10866424,0.12846511,-0.02878372,0.011139409,-0.0018909032,-0.019776106,-0.023130222,0.0051059397,0.023168419,-0.048436233,-0.032211333,0.049644523,0.029476547,0.0095234218,
-0.049282656,-0.022774805,-0.038235409,-0.024125205,-0.018395233,0.016603419,-0.0078523423,-0.013790265,0.0075018701,-0.0035167587,0.033147995,-0.051479267,-0.017021008,0.063427001,
0.0017345705,-0.030066233,-0.044428534,0.09163329,-0.057248857,-0.015482077,-0.010647926,0.029107409,0.022108949,0.031376293,0.030819326,-0.049897713,0.087737178,-0.022514271,
-0.022970689,0.0033699978,0.06794062,-0.031272918,0.037436824,0.00073334916,-0.014003556,-0.041026353,0.0073839442,-0.03064379,0.036210763,0.022674749,-0.059826092,0.0023734982,
0.0079005718,0.0075957266,0.0098431828,0.018306161,-0.019508865,-0.012991055,0.0061983114,0.016108004,-0.0041448548,0.021573052,0.0078930979,-0.036946408,-0.037935251,0.0097676591,
0.01325462,-0.015462935,0.00329413,-0.0078099085,0.017040951,0.00086676521,0.0044676377,0.0037469096,-0.016866608,-0.0066703954,-0.013902391,0.047519918,0.014289563,-0.039112833,
0.026505765,0.013764611,-0.047203289,-0.14942851,0.028403583,-0.017695337,0.0082982653,0.086532621,-2.4147204e-05,0.018899094,-0.003735141,-0.023949981,-0.10379122,-0.0055101664,
-0.25829876,-0.26278677,-0.17746716,-0.067061854,0.28858646,-0.33853123,0.12148987,-0.51659088,0.0142841,0.08643598,0.23500264,0.12652183,-0.265446,-0.088994885,
-0.012656075,-0.011037923,-0.0039104715,0.014719721,0.0032381861,-0.015757158,0.0076574642,-0.011883266,1.6635713e-05,-0.0021712503,0.010669224,0.0084312867,-0.0056103466,0.00097563678,
-0.27096007,-0.11828959,-0.40474466,0.48003304,-0.050580368,0.16386493,0.14340983,0.30808327,-0.2165151,0.33092642,-0.45394663,-0.50260592,0.024018221,-0.17215415,
0.0037616463,-0.0034231782,-0.0012884906,0.0024665664,0.024430162,-0.01588468,0.009259878,-0.0063337055,0.00046303517,-0.0021707883,0.0049645321,0.014057674,0.014909375,-0.021552366,
-0.0082018131,0.0036042173,0.0064802107,-0.016438146,0.0025666034,-0.0093559344,-0.00071533494,-0.016809042,0.0031840856,7.0622072e-05,-0.0069462608,0.013941765,-0.022941565,-0.0048244372,
0.0018888401,-0.00041883204,-0.0028620616,-0.00050529027,0.0039675712,0.0032006618,-0.0027102049,0.0068542761,-0.0037085836,-0.007763643,-0.0056869871,0.0011729506,0.0018271446,-0.007185329,
0.56677145,-0.098238991,-0.085463828,0.061857471,-0.27442092,-0.030111509,0.15095116,0.52576289,-0.097982274,0.22705775,-0.0064291701,0.014239207,0.11402996,-0.070189417,
0.44590931,0.11151764,0.32932299,0.24646123,-0.35630755,0.36965623,0.03399918,0.5385787,0.0057843886,0.20808567,-0.21286544,0.015268846,0.29682882,-0.0091120751,
1.0418788,0.17840035,-0.51199586,0.016593335,0.12812092,0.29781073,0.25545714,2.1320218,-0.076923124,0.46460346,-0.03195186,-0.22895692,0.8775267,0.33050527,
0.038909043,-0.036164452,0.073285688,-0.09782527,-0.0016094501,0.040732191,0.011496928,-0.019103333,0.0013815667,0.0063444276,-0.004284046,0.057392951,-0.15660722,0.03455,
-0.19845519,0.16208612,-0.040177379,0.11268444,0.092307451,0.034044044,0.027450386,-0.17657008,-0.0074308608,-0.11452078,0.11027713,-0.022756295,0.17328894,-0.11335363,
0.085987491,0.010463033,0.013529537,-0.12053759,0.049161783,0.0044065494,-0.0069669186,0.095257374,-0.03073851,-0.045701499,-0.0082702508,-0.033184059,0.0037093468,-0.070217645,
0.033123145,0.01292699,0.044748213,0.061458429,0.047876786,-0.04837422,0.044706118,-0.0052232963,0.011516087,0.0019781833,-0.0016964318,0.0097827008,0.083899272,-0.10005431,
0.022013087,-0.049627853,0.013695577,-0.092522318,0.013674429,-0.015135506,0.022285938,0.035533506,-0.0065829835,-0.00047025952,0.037842314,0.056536826,-0.0032544235,0.018036917,
-0.0052633905,-0.0060097806,0.00648805,0.061146139,-0.074152845,0.0111183,-0.012715911,0.041318627,-0.027288338,0.019178588,-0.0049759963,-0.010505793,-0.0058548382,-0.014359443,
-0.093919032,0.028206848,0.013527242,0.014762215,-0.029046017,-0.011323404,-0.039558511,-0.040609855,0.011968382,0.019938317,0.0011021792,0.038052006,-0.046701683,-0.026288928,
0.04173611,-0.0080744499,-0.0046009522,-0.0055845229,-0.028465486,0.027692898,0.015738947,0.055789881,-0.0097508332,0.015144328,-0.0098093107,-0.0066261043,0.0060727628,0.0040419841,
-0.050159196,-0.060813452,-0.037640449,0.083276126,-0.019749138,-0.032996693,-0.008543813,0.16596074,-0.0044075975,0.012292098,-0.015410219,0.0089042583,0.058995091,0.079413281,
-0.001718093,0.035661977,0.093241413,0.093278807,-0.071850119,-0.039552935,-0.037176047,-0.0012783673,0.0087600917,-0.015319759,0.11205052,0.10687953,0.15565079,-0.089493829,
0.015957382,0.0063377852,0.049153774,-0.0042259434,0.15134882,0.015309632,-0.018984166,-0.073185878,-0.0044325945,0.092182778,0.03160014,0.085157418,0.063250273,-0.064677072,
-0.047807464,0.04210008,0.021713546,0.088094538,-0.089623252,0.029663162,-0.055021742,0.015724023,0.0092062178,0.022052985,-0.023804878,-0.060952117,0.1405482,-0.013040611,
-0.014163621,0.038576082,-0.0010060246,-0.1093117,0.12387865,-0.062906043,0.031666858,-0.036592923,0.004357417,-0.075297016,0.022879727,0.002492217,-0.026002432,-0.11948193,
0.0030823731,-0.030894311,-0.049161995,0.071229645,-0.046863745,-0.024149434,-0.034752864,-0.0015637648,-0.025214404,0.041695661,0.026198345,-0.078944762,0.030972887,-0.019060477,
0.005723172,-0.0024018603,0.0027989762,-0.0071059255,0.0031051252,-0.002846741,0.0021783697,0.0039272763,0.0030110985,-0.00019847173,0.00048286539,0.0022046389,-0.0093525995,-0.0021160118,
-0.012386037,0.0063918627,0.00024815001,0.0074220411,-0.0010929383,-0.0002155208,0.00027451532,-0.0096771588,-0.00026595515,0.004233889,0.0050374011,0.0031488642,0.0041336693,-0.0042248288,
0.0016454109,-0.00051921477,-0.0050810453,-0.001419212,-0.0012858051,0.0022061197,-0.00016185245,-0.00057276513,0.00014357607,0.00074883128,-0.0023936394,-0.004697693,0.0012295617,0.0003608395,
0.0037316002,1.5338305e-05,0.0031505319,-0.00018503309,-0.0042905808,0.0027976,0.0012917026,0.0001220231,0.00018435607,0.0012517804,-0.0011193781,0.0026017089,0.00056968445,0.0011362344,
0.00024514457,0.0014704827,-0.0033704336,-0.0032924334,0.0031724358,0.0017380388,-0.0014902196,0.00035728009,-0.00046514942,0.00073270641,-0.0024575119,-0.0040647016,0.0031711672,-0.00060001892,
0.0011456419,-0.0013161804,-0.011533096,0.01276635,-0.0046921029,0.0062396706,0.001658657,0.010171269,-0.00016665689,0.0051306335,0.0015094609,-0.011500573,0.013009,0.0028668371,
-0.0077195377,0.0020872015,0.0089897181,-0.0028996414,-0.0030551781,-0.0023082684,-0.001061767,-0.0014674965,0.0021969285,0.002920726,-0.00038965698,0.0041805677,-0.0036957108,-0.00048812534,
0.0038134754,0.0043879399,0.00039979546,-0.0016000095,-0.0040592256,0.0037374536,0.00042063685,0.0028384285,0.0006198632,0.0013735607,-0.0030497965,0.00059473574,0.0014327,0.00040863882,
-0.0038978748,0.0022679947,-0.005628872,4.317003e-05,-2.4078285e-06,9.022636e-05,-0.003026852,0.00028930964,-0.0010373551,0.0022151855,-0.0022333134,-0.0064646882,-0.0069838734,-0.0017432044,
-1.4608992e-05,-0.0019423645,0.0044909807,-0.0031749649,-0.0056311127,-0.0027201865,-0.0037122125,-0.0063992877,-0.00077685567,-0.00097892205,0.0054901155,-0.0012529078,-0.0062696776,-0.0075385518,
-0.0020344648,-0.0062122439,-0.0015305745,-0.0042096643,0.0025424396,0.0010193821,6.6535603e-05,-0.0037873836,-0.0005198936,0.0034150703,-0.0028347782,-0.0023761765,-0.0086328812,-0.0031206588,
-7.7738885e-06,0.0020312324,-0.0034225764,0.00075495392,5.2448594e-05,0.0022045965,-0.0019196886,0.0057110152,-0.00041331582,0.00015599455,-0.0015745156,-0.0010701855,0.0011687457,-0.001931155,
-0.0020406648,0.0026234386,-0.0042358844,-0.0068107902,-0.0041452293,0.0013862166,-0.0020243376,-0.00085702912,-0.0016613903,0.0012262999,-0.00051607252,-0.0021624805,-0.0041069619,-0.0007526062,
-0.00082220215,0.0032001328,0.00050694582,-0.00047283769,-0.0012606972,0.00015710611,-0.00076526793,-0.003207634,0.0013181712,-0.0012284904,-0.0010909298,0.0017224553,0.0012286851,-0.0014807428,
0.083860263,-0.014571974,0.037975763,-0.10600071,0.050344149,-0.042133141,0.018308617,0.063994822,-0.00096816346,-0.031138014,0.011637302,-0.035068013,-0.011475976,0.0016708796,
-0.067233233,0.038187128,-0.0049175457,-0.05543521,0.062055503,-0.008730824,-0.020701452,-0.14457419,0.040401315,-0.03066977,-0.009544932,0.10226829,0.096617255,-0.033822654,
0.021687348,0.018574994,-0.019907707,0.0074016941,0.085071077,-0.031255453,0.0068466901,-0.064956872,-0.014316028,-0.01405457,0.00010175199,-0.0026880835,-0.062600905,-0.0180383,
0.0038991164,-0.02651362,-0.0092632403,-0.0015675903,0.047175554,-0.028521738,0.029939257,-0.051202534,-0.031837261,-0.011900674,-0.017014098,-0.040104488,-0.095301818,-0.031629005,
-0.018393046,0.025444657,0.0030972641,0.0038493637,0.010090581,0.010892074,-0.013444891,0.018395009,-0.015322159,0.010493288,-0.016050726,-0.042913782,-0.042586654,0.037486748,
0.086172434,-0.0075144694,0.034261173,0.012862964,-0.056781194,0.0059384871,0.03310686,0.065362306,-0.0044690062,0.013260123,-0.029812588,0.061097176,0.082557782,-0.046950503,
-0.060755735,-0.01753942,-0.15934546,0.0059049376,0.031724994,-0.035088074,-0.032296764,-0.02639356,-0.0012389113,-0.057454503,-0.022555224,-0.070217236,-0.03058728,0.009990222,
0.00043341636,0.058106118,-0.012052579,-0.027824283,-0.015338081,0.00034788001,-0.015884671,-0.021493814,0.0060778724,0.017645108,-0.016674811,0.038931351,-0.057242017,0.041109539,
0.070184083,-0.0046300118,0.15012322,0.0084810171,0.065827667,0.0077845897,0.0011484146,0.02565328,0.024618973,-0.1197645,0.013347909,0.058204529,0.078172186,0.02216583,
-0.049338115,-0.0078162306,0.0079995844,-0.0094986508,0.078227995,0.044149389,-0.0018350292,0.011453332,0.0030642828,-0.02240285,0.0056890774,-0.020829554,-0.015044842,0.025618009,
0.095376188,-0.056622936,-0.17191818,-0.055913669,0.058919011,-0.0076003048,0.012657838,0.093483428,-0.025209466,0.025461544,-0.0024686573,-0.047720002,0.0059952677,-0.035375177,
-0.066455447,0.071590682,-0.024631425,0.014250761,-0.0034469278,0.021030128,-0.00022070142,-0.027691475,0.0068892638,-0.020930024,-0.0287309,-0.0078681332,-0.098947071,-0.02746908,
-0.022663198,0.037359873,0.035115263,0.035449426,0.036268215,-0.022543317,0.0095401286,-0.01693141,0.0060980882,-0.032604981,0.0089201355,0.0090556499,0.032684409,-0.029801495,
-0.035886487,-0.00026469643,-0.0041283229,0.08195445,0.0083488422,-0.012700921,-0.017626645,-0.021472241,0.029305467,0.035185997,0.008152235,-0.019033826,0.073987378,0.062489374,
0.068170877,-0.0035641562,0.012615033,0.049066639,0.082701304,0.014370826,-0.0039696314,0.11035811,0.010409935,-0.018191027,-0.0052619677,-0.016575332,0.075849541,-0.0087263432,
0.02171414,-0.18994518,0.19354295,-0.11506222,-0.20054722,0.090418377,-0.056719414,0.17630797,-0.073228689,0.17510405,-0.10334293,-0.042987147,0.002745473,0.64255369,
-0.0041744959,0.0034511799,-0.0038445698,-0.014617211,-0.0013981043,-0.0018631449,0.0015466538,-0.0014147996,0.0045830229,-5.3082624e-05,-0.0028243498,0.0020245136,-0.013117066,0.010890764,
1.0007773,0.18330126,-0.50215234,0.00063087134,0.13121785,0.28468236,0.2527342,2.0693931,-0.067229917,0.45040385,-0.026571464,-0.22003631,0.83896068,0.34138222,
-0.0028009889,0.0066465523,-0.016524276,0.0050509113,-0.0015900933,-0.00077997825,-0.0010412228,0.0037616016,0.0064311762,-0.0023975996,0.0088172561,-0.011221957,0.0038614921,-0.015452569,
-0.011903297,0.014137645,-0.0021389054,0.0080146699,0.0042319161,-0.0074895624,-0.0074934242,0.0029807377,0.0012355341,0.0014846855,-0.0013766783,-0.00084034156,0.014176319,0.00012745905,
0.0017302646,0.0013988814,0.0056547196,0.0020666947,-0.00061073886,0.0029347622,0.0051684132,-0.0049840321,0.0028928802,0.001163769,-0.0068184536,-0.00019789229,0.005016444,-0.00020309835,
0.054110195,-0.034153503,-0.087464614,-0.027246394,-0.12199993,0.21063155,-0.049598341,0.076587937,-0.007258553,0.042506285,0.11414221,0.040502972,0.2762379,0.17615385,
0.12161936,0.006901812,0.12912809,-0.065474886,-0.14848762,0.17725847,0.082220836,0.09412386,-0.037454108,0.10607708,0.082990221,0.039407644,-0.040311306,-0.056578526,
0.13553413,-0.051907339,0.12632502,-0.37674045,-0.3000813,0.10129819,0.259131,0.37275163,-0.033230469,0.29781484,-0.17656309,0.13451141,-0.25949829,-0.56188633,
0.06336709,-0.056897053,-0.052003502,0.068550703,0.082937598,-0.051621885,0.048345937,0.049416386,0.013490692,-0.046377397,0.0081795669,-0.011996314,-0.0051187178,-0.005288275,
0.0071581086,-0.024676075,-0.052469652,0.046751868,-0.034134534,-0.064404371,0.081365101,-0.012642707,0.016241542,-0.024163884,0.020683805,-0.069053014,0.0054147368,0.03268193,
0.0054451383,-0.067211607,-0.03046426,-0.032176927,0.0061769335,0.014346549,-0.04018134,-0.032749093,-0.020729912,-0.012393688,0.046587347,0.008988985,0.0095213125,-0.018326741,
-0.031815074,0.01392604,0.075310301,0.0011683671,0.040028509,-0.030008995,-0.0015038629,-0.013745839,0.0014747122,0.01718473,-0.0050155511,0.053913504,-0.039284006,0.064365148,
0.035810482,-0.081003885,-0.023772701,-0.12985128,-0.075530327,0.019883723,-0.0040590505,0.042025898,0.0086452798,0.015748832,0.03072597,0.03037697,0.041704702,-0.059947717,
0.023853849,0.038217765,-0.0081751695,-0.03518468,0.025839773,0.061320902,0.053233375,-0.0075058081,0.0054757417,-0.024588577,0.016987715,0.00045305566,0.053965052,-0.045445999,
-0.059795796,0.019854737,0.014673298,0.085304122,0.018259046,0.044867651,-0.032543022,-0.048723366,0.010677475,0.049087035,-0.0080583641,-0.071266941,0.078650786,0.033499056,
0.038883811,0.0044680658,-0.041337211,0.023147857,0.02041265,-0.028988379,0.033193372,0.0081114049,-0.010000613,-0.011745498,0.00016661298,0.0036896292,0.0062040826,-0.0017189947,
-0.13525826,0.032671197,-0.11594863,0.0075214094,0.043327546,-0.049168198,-0.044741633,-0.11681739,0.0011295032,-0.080625002,-0.010035454,-0.11784087,0.080350255,-0.010290298,
-0.010825626,-0.025463369,0.059910029,-0.075124197,-0.036170773,0.044435579,0.0079524188,-0.035920884,0.017948444,0.013447762,-0.028460299,-0.023713818,-0.019669647,0.091860418,
-0.11672507,-0.00041533038,-0.14668638,-0.028620794,0.069174016,0.046063169,-0.067793293,-0.036872062,0.011074187,0.0019195214,0.012001029,-0.061522948,0.15826533,0.067387815,
-0.0063161987,0.04094757,0.006168084,-0.021267199,-0.015766521,0.026825485,0.011194204,-0.027625149,0.0033133854,0.011885398,-0.0432724,-0.011073572,-0.020410152,0.0071316667,
0.029189408,0.0010802561,-0.018319965,-0.024134037,0.036338419,0.0043132189,0.029610536,-0.048880099,-0.0031506179,-0.025106203,-0.0095489266,-0.0052515322,0.019990966,-5.1539091e-05,
0.042855315,0.011662878,-0.019106727,0.082774937,-0.013133011,-0.022184948,-0.041743618,0.04905172,0.0068736268,0.025711342,-0.04782479,-0.038395274,0.036349943,0.013577243,
-0.00018396893,-0.0027539565,-0.0080976743,-0.0050192244,-0.005562456,-6.3923382e-05,-0.0016150908,0.0032016027,0.00047092655,0.0042057416,-0.0020962541,-0.006467593,-0.0086812379,-0.00053330923,
-0.0048989395,-0.0048775478,-0.0065468409,0.007512986,-0.0027010063,-0.0015049308,0.00016095372,0.0017439158,0.00017715673,0.0029753001,0.0029958673,-0.0054742227,0.0037885366,-0.0012767737,
0.0020227521,0.0017604594,0.00098774603,0.0024347392,-0.0031587522,0.0031559221,0.0003725462,0.0032448729,-0.00019864128,0.0013806517,-0.00026242745,-0.0015014243,0.0020400092,0.00247951,
0.0033323592,-0.0016773971,-0.0030709774,-0.00022218955,-0.0028887134,-0.00065294102,-0.00072885733,0.0037767916,-0.001896646,0.0049756441,-6.2283485e-05,-0.0033671,-0.0015947932,-0.00036320021,
-0.00038985725,0.00046204134,-0.00060377382,0.00090011715,7.4828087e-05,-0.0006095315,0.00083194448,-0.0007250851,0.0003721014,-0.0031059348,-0.00065130876,0.0023643551,0.0016135872,-0.0024022012,
0.010470033,-0.0035436471,-0.00381828,0.0051316408,-0.0028290906,-0.0014728089,-0.00052442953,0.0037104033,-0.00059370289,-0.00065094171,0.0049486411,0.0017684008,0.0026767128,-0.0020116165,
-0.008818958,0.0044320021,0.0045625754,0.0038283057,0.004441639,0.0028612702,0.0010570344,0.0029831796,0.0025016019,0.00068124378,-0.00093659849,-0.0010597606,0.0028341631,0.0020569566,
-0.00057137815,0.0018892989,0.0020348403,0.0031367465,0.0011693595,-0.00011287267,-0.00066466594,-0.0017089493,0.00014592572,-0.00044129963,0.00011663572,0.00024798826,-0.0022816323,0.0028624172,
0.00078595939,0.00048493716,0.00092436528,-0.0049229538,-0.00043808786,0.001201857,-0.00024310786,0.00046679096,0.00025416735,-0.0017558842,-0.0010876149,0.0019946182,-0.0011610582,0.0045426583,
-0.0017248708,-0.00025766372,-0.00036174384,-0.003628836,-0.0014821023,0.0029447092,-0.00052059956,0.0046878254,0.00093355923,-0.00042574204,-0.0021884445,-0.0048982543,-0.00092067551,-0.00020788072,
0.0013445088,0.0031264525,-0.0085485444,0.00030845967,0.0016727233,1.36047e-05,-0.0015895759,0.0065567354,-0.00065701443,-0.0043310061,-0.0013133987,-0.0013602211,0.011242936,-3.2955565e-05,
0.001702724,0.0031907529,-0.0013335612,0.002290933,-0.001021614,-0.00070541786,0.00088105666,8.4536633e-05,5.0812313e-05,0.00066425523,-0.00080875256,0.00037729189,-0.0010552168,-0.00083864067,
0.0008203809,0.001347257,-0.0015694621,-0.002726618,0.0012430324,0.00086500267,0.00016669695,0.0017455431,-0.00086969768,2.9402836e-06,0.00029450168,-0.0031042836,-0.0025903567,-0.0010985468,
-0.0013517401,0.0010114764,0.0012482241,-0.00051248195,-0.00053328783,0.0016816034,0.0021120212,0.00040613597,0.0011926243,0.00045656184,0.00010753079,0.0036962608,-0.0020730085,0.0018806431,
-0.084430421,-0.02194594,0.035570771,-0.0025260061,-0.070481803,0.0039179502,0.018024061,-0.017010185,-0.023809694,-0.024512689,-0.012372344,0.03798636,0.039792126,-0.031603659,
-0.064982011,0.021041494,-0.06619014,-0.0070038386,0.066978936,-0.0426843,-0.0058963193,-0.024914332,-0.026567615,-0.0048602721,-0.0094644081,-0.13101259,-0.084667846,0.097899712,
0.019939207,0.0022633604,0.018222336,-0.055864784,0.039099961,0.003155176,-0.014088731,-0.0072194683,0.011352804,-0.028679456,0.005742134,0.045742354,-0.017614015,0.0022106521,
0.011842241,0.033686171,0.017747993,-0.037387164,0.054842215,-0.00051510976,0.0030060856,-0.013673161,-0.0035464705,-0.030900793,0.0062031514,-0.0029015429,0.0082407376,-0.012333871,
-0.0018793301,0.04143703,0.01956752,-0.015595606,-0.051120735,0.0089574338,0.013294132,0.00068031106,0.0041240389,-0.014192372,0.004012903,-0.0020062839,-0.026510399,-0.0089474308,
-0.014025318,-0.051483549,0.049569517,0.034825977,-0.064817693,0.035251158,-0.012438437,-0.0096203593,-0.0033729056,0.038084811,0.011933545,0.03440003,0.015231243,0.00580098,
-0.002398091,0.074577998,0.0095548269,0.087481615,0.085747486,0.05679701,-0.0079650009,0.028654195,-0.013847937,0.018277952,-0.077655005,0.01308851,0.047406851,0.035672738,
-0.0059408185,0.012543873,0.0287887,-0.01231724,-0.024730233,0.0316326,-0.0047003237,0.0037184856,0.0037408927,0.0071729889,-0.0055946613,0.02415615,-0.034011063,-0.029265085,
-0.084823827,0.0065322997,0.089863641,-0.023919495,0.065429043,0.012179376,0.0037797381,-0.12136193,-0.027024449,-0.056105439,0.042886795,-0.0065621448,-0.094252604,0.079574615,
0.040285027,-0.013661144,-0.024371742,-0.10187538,-0.0050054257,0.0037300585,-0.00091904804,0.0082989036,-0.006169363,-0.040243298,-0.041571127,0.045778859,-0.091828147,-0.077563656,
0.0011316445,0.0064330227,-0.1317094,-0.12533697,0.094708627,0.049636571,-0.0025664263,-0.038921334,0.0032041843,-0.061711565,-0.019080805,-0.029611429,-0.034142359,0.021755725,
-0.05958608,0.023452306,0.10003976,0.067605351,-0.0042386622,0.0010043721,0.0009099374,-0.030365606,0.018717014,-0.016800896,0.010188239,0.085212709,0.017437492,0.0099380568,
-0.024348669,0.0028571389,0.028374084,-0.0032827038,-0.031962923,-0.0046830856,0.0024008599,-0.011879301,0.010620497,0.023977308,0.014364664,0.058458567,0.00076814828,0.035869519,
-0.047479946,0.014957791,-0.019280559,0.02093844,-0.0304803,0.0012933944,-0.00052871774,-0.019519217,0.0096206618,-0.018199296,0.0084511887,-0.009581947,9.4161698e-05,-0.016068862,
-0.029009058,0.001634095,0.018753542,0.15927857,-0.0034817535,-0.021158855,-0.031791671,0.1117007,0.026901968,-0.030850327,-0.017964197,0.0074373229,0.20408015,0.070399856,
0.40917431,0.25644199,-0.31139797,-0.46559661,0.56926009,0.041788998,0.037030807,-0.13318509,0.24214097,-0.13122304,-0.38030065,0.29855706,-0.26942383,0.7065066,
0.015887386,-0.0030029472,-0.013925113,-0.019108344,-0.0090717899,0.0010051528,-0.0042302123,0.011550204,0.0019612918,0.0091528282,-0.0082607064,-0.00065241924,-0.0035199575,0.008926926,
0.12852133,-0.069713836,0.13206947,-0.38226411,-0.31688109,0.13986525,0.25683975,0.3349068,-0.037948313,0.27977546,-0.15418813,0.16166094,-0.2542937,-0.61254215,
-0.003893705,0.0028792088,-0.0027528979,-0.01938101,-0.018628793,-0.0029653797,0.0042201456,0.0042881143,0.0017780606,0.0042732215,-0.0078626079,0.0035192918,-0.021467591,-0.021769126,
-0.020426086,0.0067726182,0.011754316,0.0032655824,-0.018190463,0.021617113,-0.018299236,0.0037949257,0.0059405205,0.011903097,0.0095509727,0.00066768458,-0.0085781784,0.011923837,
-0.0016480348,-0.0025157599,0.0027661286,0.0030998477,0.0039312824,0.0027937442,-0.0023620781,0.0035977899,0.0062940152,-0.0014332626,-0.0078385328,-0.00077918618,0.0022414681,0.0058156946,
-0.047367638,0.00043652144,0.0075016089,-0.10380723,0.048174133,0.15661673,-0.075806571,-0.0013392497,-0.015413328,0.07464346,0.00078746931,-0.13146629,-0.0081430689,0.09587913,
0.0078619434,-0.074234981,0.086707467,0.17036634,0.1584458,0.086284573,-0.021539527,-0.1942699,-0.029268923,0.060259398,0.12062699,-0.078366922,0.32764044,0.062793721,
-0.099837288,0.22761175,0.079519405,-0.55637877,0.056451664,0.13523639,-0.058036202,-0.03227671,-0.26864756,0.21660174,-0.2211022,0.24067815,-0.54027856,-0.72051761,
-0.034954089,-0.017333926,0.033904175,-0.002466843,0.047027781,0.020486248,0.027064235,-0.021527297,-0.0032896592,0.024539485,0.015219789,-0.033288917,-0.1024103,0.016208167,
0.041597395,-0.041200581,-0.073528393,0.034835292,0.0059396661,-0.062081777,0.095975967,0.15179627,-0.032349642,-0.015319333,-0.036431366,0.034753313,0.06322751,-0.067702427,
0.0091160295,-0.0061285075,0.01511644,0.058434697,0.044400022,-0.025743553,-0.021818419,-0.00053273074,-0.018284392,-0.0027390031,-0.03969474,0.04725244,0.015978604,0.044672649,
-0.002026847,-0.020175995,-0.050355911,0.072170369,-0.002222513,-0.048334509,0.028723066,0.036456931,-0.0061795682,0.027442012,0.053784419,-0.015662016,0.041218618,-0.0083634741,
-0.053802361,0.027531618,0.048012576,0.04480659,-0.046290813,0.024116413,-0.0058020228,-0.011584107,-0.01355175,-0.008882979,-0.057673604,0.075877962,-0.04020294,0.088998054,
0.01576142,0.041365785,-0.02571366,-0.069772605,0.033601698,0.088355735,0.025446623,0.005766151,-0.017210867,0.0014544554,-0.0057653528,0.011548591,0.0052924317,0.027183326,
-0.037837076,-0.0082961053,0.012754644,-0.0047084844,-0.019424455,0.0056456243,-0.021107432,-0.013326288,-0.022671643,0.055080881,0.0075862645,0.016065575,-0.056371056,0.078001266,
0.035981268,-0.0094172509,-0.028520338,0.036924937,0.0022026411,0.00066326485,0.021991882,0.042118316,0.010156253,0.020965827,0.0046992012,-0.014726977,0.052389642,0.00272318,
-0.01210996,0.00043513831,-0.058875854,-0.18061774,0.15444862,-0.0052396182,-0.011230509,-0.14849803,-0.021891056,-0.099079284,0.040225116,0.0022300876,-0.085597748,0.093492898,
-0.017169159,0.0010023169,0.032952927,-0.022953813,-0.061532225,0.024305794,0.0078960369,-0.057251281,0.03341553,0.0064247112,-0.059116057,0.024079511,0.062387373,0.078510311,
0.036558265,-0.060806739,-0.14977156,0.080827287,0.012969674,0.024922982,-0.038756045,0.094303163,-0.065586795,0.02129516,-0.031747365,-0.061440982,0.038608388,-0.079053688,
0.038240701,0.0030280001,0.0089251913,-0.088506463,0.079423073,0.032179426,-0.011811512,-0.014130546,0.014625428,0.00074067273,-0.047199384,0.058370494,0.015160429,-0.011021128,
-0.0060244063,0.036268414,0.012328869,-0.018397864,-0.061367248,0.035668322,-0.0085001613,0.016931187,0.024186285,-0.00046388833,0.0041793529,0.008332719,0.016087721,0.058026766,
0.070569382,-0.042909774,-0.050854484,-0.083944778,0.094501735,-0.05831985,0.0091068328,0.022446386,-0.025914453,0.0086837878,-0.026834039,-0.0024085404,0.0054458282,-0.099244286,
0.0010641567,-0.0043500643,-0.0016818442,-0.001867244,-0.00030851979,-0.00096903196,0.00056891642,0.0011667971,-0.00036555882,0.0034741558,-0.00025298972,-0.00096274704,-0.006940654,-0.00085286199,
0.0016439123,4.3455607e-05,-0.0055100168,-0.0013623968,-0.0017296048,0.0015539424,-0.00046238102,0.0014324007,0.00067739311,0.0016923422,-0.00012191071,-0.0020582976,0.00079155911,0.0041856413,
-0.0024724044,0.0019176199,0.0035149312,-3.8790482e-05,-0.00077301006,0.0014507757,-0.00011848871,-0.0023968524,0.0012708458,-0.0017979822,0.0015513988,-0.0010529197,-0.0011753718,0.002602076,
0.00032540827,8.9108731e-05,0.0043592741,-0.0023409332,0.0025710048,0.00035750568,-0.0012842053,-0.0026426426,-0.00061855343,-0.0032880559,0.0039521725,0.0016184109,-0.0016191174,0.0037736859,
-0.00016203624,0.0014838349,0.00034116861,0.0004733843,0.0023176326,-1.2778371e-05,0.00025963037,-0.00046754445,0.0017039872,-0.0023910555,-0.0018783497,0.001836054,0.0031917794,-0.0013044583,
0.0034322918,-0.00077969948,-0.0057519185,0.0045932037,0.0025742012,-0.00061049752,0.0018572672,0.0012358432,-0.0020829436,0.00063244946,0.00011097638,-0.0037911332,0.0029144096,-0.0050423738,
-0.0037727612,-0.0020106441,0.0021183172,-0.0035471277,0.0026287372,0.0025019876,0.00097991761,-0.001494249,0.001572872,-0.0011657386,0.0019282085,0.0016974747,0.0015095558,-0.0013520355,
-0.002595376,-0.00060416834,-0.00089538665,-0.0040960379,0.0013976101,-0.00061893105,-0.00072524475,0.00073050071,-0.0002149978,-0.0030505442,0.00083385667,0.0015985479,-0.0051184229,0.0024757286,
-0.0015651211,0.00099394237,0.006160398,0.00078352517,0.00066451763,0.0023165762,3.6234612e-05,0.0019849659,0.00087835722,0.00036284949,-0.001029099,0.0017580834,0.0022475711,0.0033867536,
-0.0014851889,-0.00023549929,-7.2965067e-05,-0.0031320061,0.00058539039,0.0011765368,-3.2244791e-05,0.00041020475,-0.00061870013,-0.0003368535,-0.0029297175,-0.00068389942,-0.0045420103,-0.0014538409,
-0.0016067658,0.0018246244,-0.0040133835,-0.009007232,0.0047205345,0.0012500172,-0.00032089289,0.0040242837,-0.00029904837,-0.0034702647,-0.0007950947,-0.0028213235,-0.0033143982,0.0016069634,
-0.00057123325,0.0024831169,-0.0018033728,-0.0023508167,0.0021106611,-0.002038198,-0.0010017884,-0.0035255849,-0.00031829348,-0.0040940845,0.00063187001,9.8923237e-05,0.00036741206,-0.00024049642,
-0.0027818799,0.0035160908,-0.00022292256,-0.0066165008,0.001375913,0.0021953534,0.00044668748,-0.003114883,0.00038574419,-0.0027692706,0.0017720385,0.0016007479,-0.0032724709,0.003079468,
0.00075034176,0.00019096528,0.003560152,0.0012283524,-0.00025783713,-0.00023398053,0.0015993326,-0.002580567,0.0007774911,6.2212881e-07,-0.00040934262,0.001738806,0.00074356982,-0.00092775113,
-0.045110886,0.004637478,-0.045592492,0.015693113,-0.028412291,-0.0059336454,0.0064228674,0.001259284,-0.012021992,-0.0025675808,-0.036064672,-0.051137122,-0.018199758,0.029908239,
0.0026170745,-0.026995207,-0.045067808,0.0074329015,0.073771051,-0.04652244,0.010320079,-0.013236051,-0.048436205,0.0040617487,-0.025211236,-0.066614202,-0.051250935,0.09712757,
-0.016468324,-0.019683642,0.0031041462,-0.019464408,0.039469482,0.013245349,-0.019080268,-0.0083599734,0.012583419,-0.02620268,0.011058415,0.0023010592,0.036371842,-0.032754428,
-0.0065689642,-0.0083077529,-0.028699512,0.035510102,0.022210437,-0.015671445,0.0036619188,0.0058021557,-0.007125133,0.0076466126,0.00033084673,-0.034253281,0.050075757,-0.039627666,
-0.030762609,0.029858311,0.032431761,0.024723776,0.01061019,-0.017836464,0.019159896,-0.035583694,-0.010872506,-0.032678747,0.0020863117,0.03089895,-0.024613639,0.052431307,
-0.068719611,0.040783759,0.052591493,0.10802108,-0.031624775,0.012767194,-0.010130871,-0.061527493,-0.0030989953,0.046750138,-0.028928959,0.072577334,0.029038834,0.079206727,
0.013532164,0.068281339,-0.043940401,0.10795293,-0.048305912,0.036907549,-0.035358905,0.023209077,0.010463569,0.037979873,-0.075405513,-0.0055632482,0.1354633,0.012904351,
-0.041537155,0.019107119,0.032394692,-0.1002641,-0.016073513,0.016260965,-0.008460359,-0.050262807,0.0044923403,-0.025162831,0.03542634,0.0062722016,-0.11346907,-0.015415572,
0.0045867421,0.015203396,-0.05766458,0.0035474187,0.098122417,-0.043035915,0.0039565063,-0.011404272,-0.006432858,-0.059312934,0.0068477039,-0.04894084,0.075271415,0.12881319,
0.0080289793,-0.030568043,-0.024661852,-0.061960217,-0.016314164,0.025751396,-0.013293662,-0.02940701,0.019413353,-0.019761975,0.0042164993,0.054696498,0.0002855441,-0.018302109,
-0.0089497995,0.017311474,-0.064747228,-0.035957852,0.068865724,0.03470175,0.0093887084,-0.068716675,-0.022747825,0.00041724791,-0.043967507,0.0082920998,-0.027599242,0.07769544,
-0.051190788,-0.033136778,0.051940637,0.027114908,-0.015916712,0.014809998,-0.0033713252,-0.036399291,-8.3674381e-05,-0.042079638,0.023563478,0.014519255,0.043009107,0.010709643,
-0.0036951144,0.022745327,-0.018458871,0.041658975,-0.031156679,0.018026437,-0.01595954,0.025488054,0.024183542,0.018812562,-0.0064757243,-0.033263218,0.068802602,0.028091514,
0.013992457,-0.012842497,-0.032554041,0.0098385281,0.045835716,-0.010948263,-0.0061541961,0.035487178,-0.031116421,-0.029686821,-0.008812451,-0.027589543,0.021706424,-0.0087749297,
-0.070053932,-0.036485639,0.085304945,0.090913786,-0.08589801,-0.020588287,0.0013584107,0.033594041,0.0011599046,0.086277242,0.033102429,-0.022968393,0.058699042,0.15630295,
0.4062143,0.19024529,-0.26388886,-0.98106722,0.11665054,0.096189064,0.024057218,0.05524984,0.085528561,-0.031613781,-0.015100173,0.17341921,-0.53221177,-0.064546638,
0.0088062764,0.0047028675,-0.0058981063,-0.022989692,-0.024667581,0.0059214685,0.00055135609,-0.0038340511,0.00014860784,0.010306274,-0.0058596618,0.0057310007,-0.00870651,-0.0089355004,
-0.10492839,0.25003139,0.11413706,-0.53685754,0.053740038,0.15195921,-0.030138611,-0.028316984,-0.25695052,0.21966742,-0.25076615,0.24286651,-0.55952281,-0.70351741,
-0.0026193392,0.0018022386,-0.0083339244,0.0058165417,-0.00035516359,-0.0025746139,-0.0054426953,-0.015488086,-0.0034568075,0.00023479193,0.0019146885,0.0048890385,0.024815497,-0.014859858,
-0.011286328,-0.0013838783,0.013954264,-0.020671692,0.011985337,0.0060724524,-0.0013876881,-0.0088252044,0.0012314459,-0.0037779617,-0.0014408195,0.016078525,-0.0020073037,-0.0071299792,
0.00067126877,0.0011479529,0.0076591012,-0.001311719,-0.0051404372,0.0042596583,0.00076731667,0.00052988247,0.0015633719,-0.0012629562,-0.0032894563,0.0014508849,-0.0056096923,-0.0024990892,
0.15937911,-0.12268845,-0.33130387,0.12571136,-0.024536488,-0.020678226,-0.029579583,0.12630586,-0.012523089,0.096225795,0.0740893,-0.44175861,0.35131592,-0.070963528,
-0.01123011,0.035654431,0.22828325,0.20290583,-0.08541938,0.16052515,-0.074158897,0.22902803,-0.021240855,0.11654944,0.036147699,-0.047140969,0.033526454,0.28106306,
0.53976671,0.17261308,0.42273791,-0.014620285,0.53571587,0.086049337,0.019947971,0.61397416,0.14886295,0.21360892,0.041834469,0.21048631,0.13758696,0.67507568,
-0.011764816,0.065265382,0.090240331,-0.019507957,0.0089560032,0.026638548,-0.0089757849,-0.062622296,-0.0076182885,0.00819378,0.028094287,0.067996695,-0.069420364,0.054984513,
-0.013373377,0.037218557,-0.088952746,0.15738208,0.050883778,-0.0089351464,-0.005295406,-0.027772139,0.049716514,-0.050997185,0.069364088,0.014616005,0.21516784,-0.093393589,
0.066390682,-0.066565328,-0.075613821,0.062604817,-0.012850733,0.026088373,-0.035117132,0.11457823,-0.0064036568,0.036754087,-0.00087643975,-0.041947179,0.10918418,0.036286481,
0.039860465,0.015971262,0.023001895,-0.017201555,0.055276363,-0.035957385,0.046762689,-0.059576616,0.019797707,-0.019662627,-0.016998943,0.068535912,-0.025383066,-0.095596873,
0.013959163,-0.014448358,-0.018290386,-0.017650309,-0.020379735,-0.032383291,0.013803635,0.054182986,0.0014320805,0.012622731,0.011109212,0.027504383,0.030302409,-0.019882095,
-0.011257382,0.019691075,0.0034546883,-0.04500227,-0.012031531,-0.018394067,-0.019266073,-0.0036995044,-0.0035168291,-0.021138135,-0.007071073,0.063655044,-0.050996055,-0.032440326,
-0.065829012,-0.0079761043,-0.025311716,0.10001664,0.033310335,0.002016313,-0.03133402,0.027298667,0.0054664912,0.021566484,-0.021399787,0.042902899,0.12636232,0.02377817,
0.010467795,0.016554912,0.0099189504,-0.014811639,0.017885059,0.019591599,0.00036645735,0.0064850203,-0.019265577,0.0016709282,0.0064115245,-0.035859377,-0.038815468,0.006303629,
-0.03233773,0.02226709,-0.078531861,0.11952936,0.094254987,-0.084950303,0.059164288,0.0099636247,-0.024953497,-0.043610658,-0.04310131,0.018778845,-0.012704767,0.0093085773,
0.058486278,0.0035533174,0.04926276,0.041539621,-0.077087775,-0.016114685,-0.019385048,0.015217789,0.018974824,-0.016824979,0.057249734,0.08697577,0.14279721,-0.061070785,
-0.0082188989,-0.0033071578,0.14109909,-0.008658358,0.24066805,-0.033806857,-0.0020780002,-0.1489381,-0.020359456,-0.097367532,0.1029809,0.18134254,-0.0064586818,0.016002353,
-0.036830515,0.060746081,0.042594767,-0.054174025,0.0041689749,-0.021715103,-0.012460481,-0.041893735,-0.01663095,-0.039992561,0.010728105,0.022641466,-0.074563221,-0.044473425,
0.032703853,0.0009281081,-0.086691183,0.022960701,-0.059550298,0.0017004181,0.019189222,0.05016081,-0.006932883,0.022603598,-0.014044925,0.018579029,0.036949718,-0.067142252,
-0.0012467038,-0.028140659,0.049453579,-0.022993689,0.094109842,-0.052231073,-0.026907973,-0.073248227,9.8865634e-05,-0.0471038,0.036604313,0.023695381,-0.043484512,0.028996327,
0.0043829665,0.002231403,-0.0037498528,-0.004088659,0.0020083689,-0.0023904999,0.0021247435,0.0027292598,0.0027573838,-0.0034039237,-0.0020070383,0.0031397688,-0.0078468413,-0.0036998824,
-0.011002229,0.0041734902,0.0045631499,0.0069606213,-0.0035346184,0.0018761904,-0.0016306775,-0.0024093431,0.0023617124,0.0046448624,0.0033030569,0.0028743259,0.0020873633,0.0047584235,
-0.0019205736,0.00072180082,0.00064489839,0.0037045393,-0.0033715184,0.0013765059,0.00069461437,-0.0030870691,-0.0019982851,0.0027960174,0.00073576953,-0.0052807754,0.0016324827,0.0020351378,
0.0017152434,-0.00010416442,-0.0028606331,9.9893604e-05,0.0032814552,-0.0015713631,0.0013846624,-0.0034376024,1.022378e-05,-0.0030533877,-0.00064090261,0.0021740326,-0.0027919635,-0.0017018965,
-0.001294897,0.0016431129,0.0026457438,-0.0025741512,0.0021370495,0.0014969622,-4.4350849e-05,-0.0026892551,-1.46184e-05,0.0016866592,-0.0010631625,0.00020814208,0.00068796397,-0.00049908074,
-0.00055798357,-0.0019455368,-0.0068134383,0.0055664514,-0.00035575755,0.002487476,0.0001469987,0.0035036147,0.00048228834,0.0025258299,-0.0016519371,-0.0058285777,0.0058533944,0.0034727409,
-0.0028031709,0.00055740962,-0.00029368883,-0.00071393909,-0.0045460436,-0.0022284745,-9.7060228e-05,0.0033515621,0.00084578965,0.0034380345,3.5233645e-05,-0.0031575118,0.00083151327,-0.0013186375,
0.0024816419,0.0010906043,0.0012420176,0.00060787509,-0.0057058988,0.0016488279,0.00088594416,0.00080303247,0.0006918632,0.0041859034,-0.00098251259,-0.0017680044,0.001541489,0.0013562563,
-0.0027505009,0.00092614175,-0.0029374056,0.00045070514,-0.0036841965,0.0020872863,-0.0032222498,0.0027956463,-2.3307798e-05,0.0028238112,-0.0032806004,-0.0004362486,-0.00023130078,-0.0022340788,
-0.0034404793,0.0010474407,0.0023284384,0.0016406027,-0.001332128,-0.0014923156,-0.0027110392,-0.005909651,-0.0017555167,-0.0015545449,0.00093290567,0.0013338227,0.003274569,-0.0062931217,
-0.00055506787,-0.0040067405,-0.0010967248,-0.00063085375,-0.0037376393,0.00013992397,-0.0030386562,-0.00059710142,-0.00072834417,0.0044080696,0.0012270938,-0.0039713312,0.0015333114,-7.8045841e-05,
0.00012025049,0.0021019294,-0.00016792291,-0.00029279087,-0.0017860867,-1.4392023e-05,-0.00041798248,0.001244443,-0.0013292992,0.001860405,-0.0021795263,-0.00010571429,-0.0057546962,0.00058677966,
-0.0033924489,0.0024131208,-0.0012181366,-0.0037654647,0.0028284928,0.0015791158,-0.00048052342,-0.0013222775,-0.00086264286,-0.00096584073,6.0499113e-05,0.0012373223,-0.005127773,-0.0017544694,
3.8102244e-05,0.0015951958,-0.0028123312,0.0029638986,-0.0023152309,0.00063542525,-0.00085747341,0.0017852111,-0.00026378496,0.00021695525,-0.0024291399,-0.0030923786,0.003234407,-0.00041875175,
0.047760216,0.021282066,0.093152081,-0.081665474,0.021706502,0.01198592,-0.013080828,0.0033418989,0.029107941,-0.035082522,-0.039411637,-0.012887025,-0.017336213,-0.029892701,
-0.063921649,0.040831971,-0.017027963,-0.086188236,-0.0058316551,0.028083058,-0.010459576,-0.043454516,0.015165781,0.029943412,-0.056314676,0.04782413,0.0083642222,-0.0045729666,
0.051654476,0.026681828,0.053874648,0.043797442,-0.0023279463,0.011613922,-0.012466541,0.022414382,0.0051831725,0.0053401775,-0.018847199,0.041955857,0.047328431,0.0034639253,
-0.032797986,-0.022214076,0.015560262,0.037549914,-0.010404726,-0.00070410994,-0.0055680697,-0.041567351,0.00033390743,-0.024486376,0.033557562,-0.037147768,-0.0096880244,0.040234114,
0.001202826,-0.015290231,-0.010183064,0.044472252,0.000138789,0.0058092954,-0.019237493,0.0063902732,-0.012140211,0.013038742,0.0012867655,-0.039533277,0.036207203,0.024438587,
0.0062065094,0.038786187,0.053456344,0.034475531,-0.043653196,0.022578619,0.0014283606,-0.0061159714,0.0040654603,0.017129792,-0.025159945,-0.01001865,0.089966788,-0.041922083,
-0.039223361,-0.041938865,-0.041807494,0.027909359,-0.034471498,-0.0033837551,0.0025691456,0.010177335,-0.04051821,0.014464905,-3.4883871e-05,0.0019292168,-0.071692384,-0.011151267,
0.010594412,0.061716384,-0.010314269,0.015091267,-0.0079247192,0.0099599483,-0.00012859755,0.001435503,0.010031508,0.044452946,-0.068945844,0.077710495,-0.029203314,0.022424706,
-0.078516009,0.011880504,0.12660811,0.037657139,0.039300775,0.027748519,0.0034543675,-0.00072028758,0.021836867,-0.061681731,0.034509982,0.012878283,0.0042395006,0.068683902,
-0.053239175,-0.017920178,0.017691213,0.023552246,0.077883783,0.02294374,-0.0077519348,-0.0031023925,-0.031008826,0.0042639575,0.01355295,-0.015805781,-0.0088437979,0.01466517,
0.0041501975,-0.026968167,-0.04511034,0.094965134,0.050588997,-0.0011761857,-0.0043607271,0.034124741,-0.040697739,0.025619816,-0.003678392,-0.051133177,0.042562396,0.012011435,
-0.047444912,0.023642571,-0.030458612,-0.00860764,0.022683742,0.030361641,-0.018323311,-0.0085213332,0.0081799769,0.0085602456,-0.05147152,0.0093921676,-0.031293741,0.04821467,
-0.0024140493,-0.0024074043,-0.0065249121,0.0027351993,0.010835934,-0.014588685,0.0099784494,0.016783308,-0.00021878154,-0.012496435,0.014067475,-0.0033678609,-0.0075166097,-0.010551383,
-0.010434081,-0.018520723,-0.048740163,0.002824326,-0.00011348431,-0.0076838994,-0.0093979513,-0.010323412,0.012351284,0.035138383,0.033410551,-0.066853939,-0.01506061,0.064241931,
0.084784631,-0.03381328,-0.025513138,-0.070833745,0.085943691,-0.036913929,-0.0048181304,0.060968532,0.015696875,-0.04547704,0.0055708108,-0.031102196,-0.020021492,-0.0024297689,
0.097475517,-0.18349822,0.081686059,0.36369636,0.31927916,-0.020412885,0.037075533,0.29728442,-0.17584191,-0.1914516,0.28730443,0.28379624,0.10318123,-0.13034544,
-0.0014957999,-0.000930658,-0.00097827903,0.0061441076,0.0071486456,-0.00058337386,-0.0044899252,0.0067779709,-0.0028353997,-0.0092635716,0.0032752524,0.0062746399,0.016908334,-0.012579187,
0.51956983,0.18429185,0.44755345,-0.027767812,0.49272619,0.094196956,0.030785233,0.61330721,0.13759661,0.21298082,0.043919628,0.2371908,0.12103484,0.66350584,
0.0138847,0.0013035677,0.024539173,0.00023672286,-0.0035776879,0.0023732098,-0.0032280556,0.0073036108,0.0013446162,-0.00013585092,-0.0045246113,-0.0014597187,-2.2536747e-05,-0.013017255,
0.010754099,0.004578105,-0.044720966,0.0034348207,0.020740866,-0.00037659615,0.00020387346,0.02523199,-0.0056830092,0.0053397743,-0.0044229306,-0.038356227,0.020716094,0.0014013683,
-0.001005655,0.00431559,0.0036872282,0.0026385763,-0.0073224925,-0.0034697868,0.00070125648,0.0053187986,0.0034769432,0.0077481989,-0.0029989198,0.0059642526,-0.012277435,0.0077729514,
-0.12450973,-0.13845002,0.0078052459,0.29595133,0.15457376,0.027990245,-0.048718423,-0.19857032,-0.069109369,0.02800815,-0.011511299,0.068599039,0.18177906,-0.013694305,
-0.25898352,0.095945066,-0.14032277,0.065179905,0.10530689,-0.22342101,-0.033121966,0.033268963,0.027949717,0.1190386,-0.097762589,0.10292672,-0.39412375,0.12943796,
-0.42675935,-0.030133329,-0.15119473,0.8498327,0.43224045,-0.026167926,-0.24401286,-0.18812382,-0.12725667,0.25828169,-0.034470038,-0.3763151,0.0015562818,0.6847058,
-0.1066563,0.03834197,0.10708039,-0.042540822,0.061340116,0.030332813,-0.02744032,-0.14864068,0.0028663493,-0.069122923,0.0066364755,-0.048382727,-0.050336114,0.075822911,
0.073879157,-0.36543903,-0.17094909,-0.11359062,-0.10905609,-0.035438269,0.036417219,0.15942384,-0.0062585721,0.072533441,0.21247246,-0.22477894,0.11621062,-0.076654713,
0.0038267859,-0.077195462,-0.049432944,-0.00038353053,0.024994684,0.0069317154,0.0057303573,0.034420149,-0.022348686,0.0089698195,0.0094487416,0.0030180739,-0.01670053,-0.011470999,
-0.00084935079,-0.049084304,-0.010803292,0.079047355,-0.028479671,0.0091179456,0.014660669,0.00091245616,-0.014589301,-0.017450196,0.046277143,-0.040879792,0.036863036,0.016004902,
0.020259771,-0.026203406,-0.038872339,0.14063787,-0.053375231,-0.033590481,0.011707277,0.054565031,0.0058133394,0.074745627,-0.036666912,-0.025996167,0.12624357,-0.013020419,
-0.0081299314,-0.0092645191,0.012852816,0.05297726,-0.0052361924,0.011006006,-0.0095059561,0.044303482,0.012040845,-0.01347697,-0.0011981128,-0.026303421,0.071732054,0.03381297,
0.047711543,-0.077100205,-0.052038365,-0.037317746,0.016665569,0.025548152,-0.0088879389,0.064344235,-0.010554458,0.015833389,0.050480858,-0.019673217,0.08808883,-0.002836675,
-0.012133084,0.038592524,0.016395694,0.0034438656,0.040097021,-0.03512666,-0.020968766,-0.010999458,-0.022222905,-0.030273204,-0.019289853,-0.030856507,-0.063015879,-0.013044431,
0.043466338,0.012484387,0.062235922,-0.18119067,0.054336395,-0.010484699,0.044060988,-0.068023003,0.026196066,0.020392574,0.0057376142,-0.03065983,-0.16551727,-0.009851537,
-0.017562266,0.080209851,-0.0092964983,-0.053490327,0.022199854,0.037897105,0.0067198382,-0.12812495,-0.013155178,0.029715667,-0.015182673,-0.0073483511,-0.076053964,-0.00021659422,
0.00031004081,-0.13953356,0.1212865,-0.081875816,-0.023884659,-0.010623704,0.033656971,-0.027606478,0.0058947417,-0.14269123,0.37470939,-0.013896955,0.00030003747,0.076444041,
-0.069836761,-0.012880325,0.035594927,-0.004499605,-0.020998798,-0.0021048163,-0.0030824083,-0.1059213,0.0080336424,0.0045771205,0.068853089,0.028430043,0.01110761,0.0065138537,
0.038245517,-0.051169866,-0.026284956,0.0010005696,-0.063399579,0.023709837,0.011032932,0.079462573,-0.039335227,0.047287697,-0.004010712,-0.052982704,0.023883655,0.01157562,
-0.054016207,0.014430716,0.14333987,-0.073231435,-0.027257112,0.025194444,0.02015861,-0.073093803,0.027276272,-0.040114484,0.002831466,0.082407177,-0.049227184,0.048725272,
0.0015412205,0.0034814459,0.0028227215,-0.0024834001,0.005225495,-0.0017758561,0.0016427887,-0.0031995198,0.0012431228,-0.0040892206,-0.0024332381,0.00062233962,-0.0022148831,-0.0054195075,
0.00045368728,-0.0078533605,-8.5794366e-06,-0.0072659685,-0.00093129584,0.00068326426,-0.0039497146,0.001643666,0.0076983115,0.0001215336,-0.0035569751,-0.00031414852,-0.004268504,0.0055135508,
-0.0057859381,0.0026720667,-0.0087025107,0.0029521139,-0.0024930327,0.00070905908,-0.0039749409,0.0079665512,-0.0015960231,0.0050653601,-0.000193113,-0.0044795257,0.0019643694,0.013602516,
0.0010809387,0.00066757607,0.0076132533,0.0017762211,0.0044467376,-0.00063661962,0.001001089,-0.0075140892,0.00071156345,-0.0022803798,-0.0016200739,0.0088710702,0.0020749521,-0.0061740933,
-0.0036326417,-0.0027950855,0.00034861064,0.0069023975,-0.0028914183,-0.00042617692,-3.6511473e-05,-0.0009650561,-0.00095825833,0.0021202448,0.00068637505,-0.0012132889,-0.00024303942,0.0026456849,
-0.0029167877,0.0001384912,0.010515807,-0.0048430227,-0.0044094915,-0.00092940565,-2.7182718e-05,-0.0069395294,0.0012513043,-0.00069266015,-0.0014989452,0.01233193,-0.0048243651,-0.0082503822,
0.005674144,-0.00088859744,-0.0080680239,-0.00014812472,9.7681859e-05,0.0013264887,0.0021766341,0.011822192,-0.00025589953,-8.6418767e-05,-0.0015770294,-0.0053016141,0.0016052234,-0.0016446339,
0.0014689946,0.00074382743,0.0019805908,-0.0019841577,0.0010324651,-0.00041285399,0.00038176322,0.00010636741,0.0011266847,0.0016073737,0.00072796337,-0.0012891333,0.0001576973,0.00021448001,
0.00079779159,-0.00079448613,0.0020977613,0.0010575178,-0.00654262,0.002087539,-0.0029150673,0.0071399535,0.0010007298,0.0033904067,-0.0018114333,0.0066689451,0.012303504,0.0037069732,
-0.00088809651,0.0015756075,-0.010423847,0.00044106338,0.007737094,-0.0012140169,0.0011156027,-0.00048949203,-0.00093066992,-0.0037783351,-0.0021298879,-0.0066475378,0.0074729791,0.0010357102,
0.0025555461,-0.0025133731,0.0026515466,0.0092070752,-0.0083090326,-0.0029891881,-0.00083683136,0.0066021759,-0.0022961562,0.0032141606,0.014130432,0.0023095125,0.0095657746,-0.0026238713,
-0.0017705236,-0.0020636663,0.0062689551,-0.0038348138,-0.014239282,0.00060856482,-0.0027195769,-0.0063027237,0.0011159477,0.0067147026,-0.00078534904,0.0096148188,-0.004463061,0.0033126886,
-0.002273049,0.00087052869,-0.0046105056,-0.0041358483,0.0054904736,0.001264472,0.0014528846,-8.1723628e-05,0.00097874602,-0.00063428506,0.0013178573,-0.0058062982,-9.2710425e-05,-0.00078964763,
0.00053761447,-0.0012861808,0.0010342798,-0.001876436,-3.0144924e-05,9.9154682e-05,-0.00074253656,-0.00040688335,-0.0010111396,0.0012468537,0.0019831236,0.000160082,-0.0016062976,0.0026589933,
-0.039191854,-0.030689791,0.029671166,0.13189489,-0.036875476,0.0044719054,-0.026647282,-0.018017302,0.0071839784,-0.016200201,-0.012924168,0.063703887,0.0069632043,0.0084131504,
0.0082792191,-0.044117957,-0.013666891,-0.036645526,-0.060569025,-0.03473285,-0.011653168,0.010546297,-0.0079478841,0.028606653,0.052695981,-0.074897452,0.056797062,-0.044339526,
-0.03390655,0.0014490517,-0.0043605161,-0.0095909531,-0.002775116,0.037885022,-0.018640347,0.0037257401,0.0018759488,0.0026039483,-0.038813099,-0.025910234,0.046226576,-0.0089675688,
-0.0020765292,0.013796914,0.027304832,0.015136504,0.0079508302,-0.013887248,-0.018993851,-0.013389436,-0.002679823,-0.023615972,-0.0096322699,0.0092920742,-0.0093233345,0.051480501,
0.04372789,-0.03524081,-0.034155653,-0.019029343,-0.065240385,0.00045042347,-0.0007698494,0.0204562,0.0094713788,0.05501568,-0.0056727242,-0.071528327,0.047772319,-0.072351104,
-0.033421026,-0.010735731,0.010316278,0.14149681,-0.042588972,-0.046467131,0.019969252,-0.059193705,-0.0087919707,0.019162623,-0.0060773977,-0.065730607,0.039507461,-0.14883669,
0.027372277,-0.018417083,-0.069660808,0.029905583,0.059439775,0.016312115,0.0001351077,0.046717648,0.012529679,0.094099795,-0.010926203,-0.081402404,0.040431496,0.093229914,
-0.046567358,-0.046694934,0.015513366,0.032374672,-0.041997016,-0.0074822072,0.0056572848,-0.00018176338,0.010612177,0.0058828711,0.021908101,0.050032576,0.047314888,0.011292516,
-0.001727715,0.016813316,-0.062484876,-0.11352903,0.10812462,-0.023634629,-0.045111166,-0.089827535,-0.022998058,-0.078199999,0.00093188175,0.099980361,0.010280169,0.0021295858,
-0.024774791,0.024283521,-0.016093873,-0.0097680502,-0.025163251,-0.0039599444,-0.0054952652,-0.078394437,0.025179838,0.027531978,-0.011219826,0.043872929,0.03036465,0.087790783,
-0.037816483,-0.055314382,0.040837638,0.052948333,-0.0074622858,-0.042884093,-0.0070312884,0.018625042,-0.0033729933,0.0026019197,0.022693946,-0.050921933,0.02764041,0.089182185,
-0.028016309,0.030422777,0.015827714,-0.0083068438,0.0081631174,0.035234677,-0.0075101144,0.005266523,-0.00021890899,0.045543817,-0.016234531,-0.053253157,0.030610965,0.079808229,
0.03452802,0.035079092,-0.021720179,0.0088599497,-0.03824574,-0.026466335,0.0098089414,0.019119166,-0.0079476361,0.013106614,-0.049925644,0.012650834,-0.037037246,-0.0066650428,
0.0068589131,-0.041129656,0.067380484,-0.044300915,0.022711501,0.0053476427,-0.0085177558,-0.030722658,-0.0034507583,-0.015842426,0.063482963,0.077354287,0.012876948,0.039141402,
-0.027200961,-0.062968155,-0.011594758,-0.09414943,-0.0044881929,0.0019759115,-0.0045330742,0.028403484,-0.040132399,0.0008685015,0.002007727,-0.025686666,-0.05735461,-0.0018687854,
0.41939523,0.3322529,-0.27034833,-0.35586374,0.24864032,-0.20942042,0.12618772,-0.17917813,-0.034131801,0.0035356171,-0.20323671,-0.2014528,-0.81059398,-0.42060056,
0.0047916776,0.0029294945,0.0093350312,-0.013209988,0.0068809426,-0.0002861591,0.0018406666,-0.0093135743,0.00073218911,-0.0037992635,0.00017740922,-0.015777376,-0.0065766471,-0.0016271987,
-0.40669627,-0.029143051,-0.14927971,0.89611637,0.39636409,-0.034254857,-0.23845695,-0.17755881,-0.10963457,0.28194202,-0.051029356,-0.39260289,0.039160007,0.66491932,
-0.016638374,0.0011825288,0.0037544467,0.019696867,0.0015532505,0.014863213,-0.012854739,-0.010214194,0.0014126535,-0.002997238,0.029167238,0.010961549,-0.0059026704,0.011317787,
-0.0029623726,0.011130651,-0.048982005,0.0073599123,-0.025379571,-0.0023735161,-0.00060711906,0.0084429339,-0.00091474693,0.010477594,-0.0041860478,-0.025947876,0.0057105356,-0.024050265,
0.0060101643,-0.008301231,-0.00033456823,-0.0025190732,0.0064592427,-0.015927615,0.0055390499,0.00019558158,-0.00094161713,-0.011771163,0.0035898263,-0.0026088797,0.00098129952,-0.0030258084,
0.052232916,0.027953221,-0.40000049,0.42531749,0.083987153,0.012053783,0.032019056,-0.12284684,0.071835611,0.077922125,0.011272725,-0.40151885,0.36964872,0.14684477,
0.032992138,-0.17033751,-0.046777943,0.10223763,-0.2001098,-0.062619485,0.10042595,0.11504797,0.031831697,0.14377871,-0.083102329,0.035054032,0.19546986,0.25218565,
0.27364742,0.40924439,-0.071435218,0.025426231,0.47813463,0.28674959,-0.091961272,0.59416646,0.23372886,0.024843701,0.19435888,-0.73801796,0.6831491,0.78361049,
-0.039211077,0.00012499666,-0.069860109,0.11354039,-0.046782501,0.022288409,-0.028033268,0.0053483482,0.033305926,0.060170178,0.010585076,0.028502971,-0.090317088,-0.01885213,
-0.016423077,0.01970496,-0.027531136,-0.051607172,-0.042962754,0.16487857,-0.0018351377,-0.061363024,0.060846705,-0.035981504,-0.20281524,0.068237554,-0.19820625,0.038781112,
0.02262351,0.024244231,-0.14845477,0.10127465,0.0086422631,-0.0011108485,-0.0044302492,0.035260256,-0.0023098459,0.046163798,-0.023083156,-0.13122677,0.011203846,-0.10777807,
-0.00070183165,0.11175522,0.024013086,-0.033133742,0.044841462,0.011704357,-0.02412906,-0.03956069,-0.0097567933,-0.070362075,-0.073666334,0.18007673,0.068608424,0.0094824502,
-0.026061262,-0.1033183,-0.14460398,-0.1635558,-0.04645008,-0.001824598,-0.0071248451,-0.038846924,0.013164185,0.0016198487,0.063884175,-0.20398474,-0.088299359,-0.020485674,
-0.016687935,-0.0084268824,0.082870322,-0.21648947,0.096242257,0.014331262,-0.030038237,-0.066921209,0.011170851,-0.0022669659,-0.040775577,0.094625815,-0.2020109,0.07425427,
0.033539286,0.049887386,-0.02019152,0.044376282,-0.018920187,0.012316719,0.03035869,0.0031381718,0.0083025148,0.032428947,-0.060935272,-0.04422478,0.085555206,-0.098950936,
-0.030861624,-0.013453662,-0.03503183,-0.030692119,-0.0048787471,0.0021218472,0.013285951,0.008374829,0.01115931,0.021467446,-0.010757885,-0.04695193,-0.034733139,0.0078467518,
0.0028030965,0.039512959,0.011562657,0.12516894,-0.079000667,-0.061400197,0.0065531553,-0.041223912,0.0028761053,-0.015095745,0.082368266,0.014132743,0.021450118,0.040319239,
-0.068208453,-0.099383843,0.066151075,-0.052075142,0.043706955,-0.038518292,0.035209531,-0.0078179218,0.0017272657,0.0044568864,0.083934431,0.075478648,-0.14598635,0.0066884037,
0.12881335,0.21813974,-0.11097441,0.11248504,0.0027078752,-0.013616858,-0.01405796,0.078701003,-0.06027185,0.12478554,0.0097024997,0.049073791,-0.039969661,-0.13817284,
-0.096636182,0.074368724,0.20747032,-0.16496891,0.060070705,0.0477172,-0.052760764,-0.12000824,-0.019892072,-0.093567685,-0.085734261,0.20034691,-0.24160583,0.047930567,
0.097767329,0.041952546,-0.17012029,-0.053442444,-0.01095834,-0.00039309537,0.0099738143,0.043957925,0.0042417327,0.01471178,-0.083336651,-0.021000994,-0.046689324,-0.041792445,
-0.088988207,0.050166391,0.24770942,0.078428078,0.030250115,0.037913459,-0.049590237,-0.074042043,-0.023760469,-0.041292457,0.029837419,0.075147197,0.073355727,0.0014771166,
-0.0031662174,0.0012094899,-0.0035823491,-0.0070752828,-0.0050302317,0.0046830489,-0.0015970912,-0.0024564912,-0.00061002689,0.0009392942,0.0010235515,0.0062954812,-0.006685867,-0.0012654946,
-0.0083807602,-0.00064481991,-0.0042242761,-0.0074519202,-0.0029603085,0.0042188739,-0.0020574858,-0.0065183121,0.0013661369,-0.002578084,0.007395189,-0.00032718517,-0.013625471,0.0022120009,
0.00098405957,-0.0022606242,-0.0013449792,0.0021773825,-0.0042278125,-0.0010615567,-0.00081175152,0.0052166189,-0.00021106441,-0.00029376142,0.0041576111,-0.005961868,0.005477444,0.00019903235,
0.00090389288,0.0024584927,-0.00028058559,0.004544699,0.0035245974,-0.0001793749,8.5616474e-05,-0.0015582111,0.0012226763,0.0011811458,0.00031588717,-0.00047014934,-0.0009129166,-0.0018720867,
0.0013434012,0.0030017131,0.00070623598,-0.0011462398,0.0038179889,0.00020179129,-0.001644013,0.0018811075,-0.00086526728,-3.7432622e-07,0.00039457562,0.0023982233,-0.00031219423,0.0031564059,
-0.00056629254,-0.0041512846,0.012388979,-0.0045109095,0.0094858499,0.0014542773,-0.0005155993,-0.0076351121,-0.00032875078,0.0029513784,0.00061011205,0.0083206508,-0.0044698729,0.0078587206,
-0.0046148265,0.00042224988,-0.0024331347,-0.0040163105,-0.00058994158,-0.0024004858,-0.00078714672,0.00051980359,-6.5026636e-06,-0.0029100575,0.0021033356,-0.00095016236,0.0060599589,-0.00054062942,
0.0009049381,-0.001164421,0.0030856565,0.00082533222,0.00051975054,-0.0033472848,0.00055663357,-0.0014910527,-0.00070244961,-0.00026742621,0.0029970587,0.0046682196,0.0013719883,0.0019023201,
-0.0019453883,-0.0043021641,-0.0041178746,-0.007238974,0.00094894574,-0.0018128349,-0.0032031586,0.0020235201,0.0017279253,0.00071815364,0.00062793323,0.0028677486,-0.0048545361,0.002975834,
-0.0038083834,-0.0015536683,-0.004824544,0.0066894103,-0.0049636053,0.0017948812,-0.0016763863,0.0010818104,0.00053503942,0.0032619621,-0.0018704902,-0.00022450812,0.0080736683,-0.0017559103,
0.0062159722,-0.0078913353,-0.0032935755,0.0072637926,-0.0025083465,0.0014133958,-0.0015146272,0.0028512748,0.00083268527,0.00015525373,0.0068684823,0.004693438,0.0095266208,0.0011117017,
-0.00084570793,-0.0040117405,0.0026307269,-0.0016672525,0.0029322448,-0.0011105044,0.0002645488,-0.0052773878,-0.00022731032,-0.0027505217,0.00094692708,0.005658222,-0.0036614153,0.0028441505,
-0.0049426462,0.0024015981,-0.0036598718,-0.00063330274,-0.00017790813,-0.0024915309,-0.00015060205,-0.00044866677,-0.00096131153,-0.0038317573,0.00050518943,0.000322202,-0.0076995796,-0.0020981922,
-0.0045866693,-0.0039382477,0.0011114074,0.0043951744,0.0018213782,-0.00051176941,0.0010005394,-0.0029452138,-0.00014953039,-0.0028424236,0.0021895529,-0.00077452856,0.0012351161,0.00019411434,
-0.0087637592,0.072689854,-0.093605299,-0.15609632,-0.054223716,-0.019273783,0.018873952,0.011317544,-0.0059766776,-0.012974724,-0.025293576,-0.11181394,-0.10615431,-0.051845952,
0.014473341,-0.01545964,-0.043658058,0.053376677,0.057295405,-0.026579654,0.0089756521,-0.011830781,0.006390223,-0.012919395,0.042898292,-0.005323127,-0.030205277,-0.029456594,
0.012592019,0.0435416,-0.02425098,0.061703329,-0.018766522,0.0025278304,-0.0092675487,0.016612831,0.0076917555,0.021785413,-0.017289567,0.0036320071,0.10749336,-0.018476157,
-0.00042073935,0.10323436,0.022426002,0.0011901673,0.033274431,0.032227607,-0.0078760755,0.01200548,0.019498862,0.0094154709,-0.06975322,0.075266512,0.033613222,0.046715248,
-0.044590409,-0.027968561,0.0059161139,-0.028403874,0.009452643,0.021315839,-0.011120598,-0.05324004,0.020314992,-0.05231978,0.029073482,-0.026227651,-0.0018254536,-0.00025516013,
-0.029247063,-0.10168384,-0.071233924,-0.011351088,-0.034216343,0.00080874068,0.011355783,-0.066088261,-0.014464677,-0.091513893,0.032859332,-0.0011326618,-0.047928192,-0.016768618,
-0.0070744155,-0.027013217,0.051900505,-0.050777753,0.031850864,0.00078828668,-0.031999527,-0.022899701,-0.041393757,0.035092474,0.079950606,0.053954179,-0.11923981,0.03214785,
-0.018039546,0.054553131,-0.024738474,0.081167915,0.037185061,-0.0084222772,0.0023581296,-0.011982671,-0.010342048,0.045778984,-0.046026006,0.11313365,-0.029348984,0.030245109,
-0.078829039,0.028395492,0.22355143,0.064276556,-0.045562645,-0.0023167266,0.056648379,-0.071113029,0.018969462,-0.039709906,0.076982307,0.012991347,0.0056348757,0.014877604,
-0.027716619,-0.047043968,0.062386469,-0.037976623,0.10255941,-0.0041730145,-0.031339582,-0.051796756,-0.015053392,-0.096206479,0.011120526,0.10682936,0.12299736,0.01591397,
0.09113654,-0.0089774999,-0.0065867464,0.0027281444,0.041805448,0.013337885,0.025019112,0.040123703,0.02630129,-0.023194766,-0.04126589,0.053276254,-0.04644804,-0.013316395,
-0.042394344,0.032461423,0.057135157,-0.0819601,0.050653328,-0.017241048,0.0014494084,-0.034078431,-0.0019953045,-0.0090297837,-0.043778121,0.041727887,-0.030769458,0.037630715,
0.026903062,0.038963882,-0.032858246,-0.039881899,-0.023435946,-0.00588418,0.012443063,0.039725293,-0.011800837,0.030995278,-0.077513373,0.010864526,-0.05200514,-0.058960866,
0.024201012,-0.0068036243,0.046728329,0.080119522,-0.00053460554,0.016580072,-0.021208573,0.013691422,-0.0028016926,0.014605981,0.026249735,0.00046580476,0.075093959,8.0266847e-05,
-0.0094259687,-0.015577191,-0.084046604,0.33969748,-0.034662579,0.015851765,-0.045282756,0.048254924,-0.035234095,0.011584482,0.02799798,-0.082702833,0.29073561,0.035292204,
0.019443818,-0.27314354,-0.10796741,0.11341227,-0.80341053,-0.027247228,-0.0017419405,0.03240354,-0.12203458,0.54090804,-0.22856271,-0.37800602,-0.69455684,1.3216099,
0.0038459081,0.018681512,-0.0035850872,-0.018384423,-0.0011283237,0.01129548,-0.013812758,0.0068651253,-0.0088232074,0.021150434,-0.014932285,-0.001573408,0.0018600309,0.0022992899,
0.29045284,0.3602711,-0.087019083,-0.066965735,0.47817755,0.28895132,-0.091458994,0.58784189,0.24124851,0.013075937,0.19410146,-0.7357059,0.63296169,0.7943837,
-0.017526328,-0.012055097,0.020615361,0.011632913,-0.010414774,0.0016378015,0.0059157428,0.0060187683,0.000297227,0.012387609,0.011248946,-0.018827442,-0.032893493,0.015838351,
-0.0092596239,0.00076917851,0.0059270442,0.030734044,-0.020079791,0.0028709495,0.0057732794,-0.012976898,0.0045966216,-0.0077173186,-0.0023321482,-0.011018186,0.022868734,-0.0085402054,
0.0063339712,-0.0043142896,0.0023571557,0.0023170527,-0.00010487388,0.0021997072,9.641546e-06,-0.0016345193,-0.0044064786,-0.0038141076,0.001633255,0.00033438067,0.0037259041,-0.0096335408,
0.088927714,0.058841795,0.19580265,0.12677774,-0.25750661,0.04470215,0.051950305,0.046044138,0.065214489,-0.0064302736,0.1102501,0.075416431,0.20565438,-0.095773416,
0.19752559,-0.094982878,-0.1368192,-0.081759433,-0.031068422,-0.0050923204,-0.084896834,-0.00020961308,0.032746126,-0.21083236,0.10070894,0.019874071,0.36292647,-0.0066881826,
0.45059581,-0.47641428,-0.40395127,0.99899505,-1.1589221,-0.024485306,0.1693007,0.27437637,-0.30498441,0.38630387,-0.32707016,-0.1474368,0.35447859,-1.0664501,
0.01373108,0.018821204,-0.026942279,-0.058624682,0.017693017,0.0060508299,0.037095213,0.037695215,-0.0019489672,-0.06738469,-0.015350745,0.013067214,-0.032178472,-0.011562559,
-0.13982735,-0.073911894,0.11135482,0.11485842,-0.012687707,-0.055340312,0.00263879,0.028267925,-0.041210807,0.098123772,0.14114361,-0.15961735,-0.10019834,0.019955782,
0.097711704,0.036016033,0.055728115,-0.071996324,0.058487346,0.018566528,0.029614092,-0.0097889122,0.010544809,-0.019380192,-0.038614927,-0.0053907996,-0.038385402,-0.042484932,
-0.052376253,-0.068000967,-0.059171324,0.14173586,-0.070871741,0.0020546595,0.0088499796,0.043737985,0.0096713939,0.034113205,0.045800788,-0.10780246,-0.039106296,-0.019144024,
0.088704687,0.074753739,0.0076311001,-0.023458793,0.057592128,0.016413511,0.01602118,0.068809654,-0.010740879,0.040518287,-0.096700649,0.053244864,0.046185067,-0.031826537,
0.026727211,-0.0010561701,0.013844229,0.03148833,0.035208841,0.0039299031,0.006189926,0.050442031,-0.013941888,0.017249383,0.034716809,-0.017865214,0.028313745,0.058508596,
-0.026244036,-0.026598435,-0.036931676,0.041025868,-0.055341298,0.0056875467,-0.003217674,-0.026477576,0.0089638982,0.0031004511,0.018563302,-0.041011234,0.034250052,-0.0036616922,
0.0069849645,-0.0019863349,-0.019184851,-0.0046854138,0.014417252,-0.040238423,0.012437712,-0.0064699326,0.0071703391,-0.04042759,-0.0044360963,0.0090023825,0.0375001,-0.022927745,
0.043362353,-0.011137649,0.079397988,-0.048793862,0.10985158,0.029477748,-0.016022142,-0.016828206,-0.030197881,0.046719178,-0.065438781,-0.032315551,-0.010380566,-0.025163164,
0.0061184958,0.043161516,-0.043234596,-0.035645535,-0.010198071,0.03058374,-0.022398506,-0.035476271,5.687158e-05,0.003533764,-0.070147007,-0.0098605279,0.023365255,0.023613915,
-0.13678174,-0.10160326,0.12783335,-0.040364743,-0.068118791,0.027792834,0.024578445,-0.063869506,-0.0052634105,-0.017170469,0.1391249,-0.14617672,-0.19970631,0.044579862,
0.044351543,-0.010360322,-0.021686838,0.042888981,0.056145202,-0.014099254,0.032100925,0.026815205,-0.012707304,-0.037332891,-0.064112511,-0.045805919,0.097847807,-0.12080297,
-0.049917076,-0.011371951,0.075974397,0.015506703,0.026969099,-0.012908384,-0.021111821,-0.031080546,0.0048380641,0.029927933,0.10073655,-0.0016093134,-0.10077697,0.12042204,
0.032120095,0.046968437,-0.046675061,-0.039764589,0.043424676,0.034636928,0.028938343,0.03482151,0.0073811113,-0.027960885,-0.142405,0.024534417,0.0045707811,-0.11416804,
-0.00095426014,0.0025664045,0.0019844059,-0.00099314073,0.0042683137,-0.0012841421,0.00060023262,0.00037407193,0.00015012978,0.00091176177,-0.0013049229,-0.001775331,0.0020230845,0.00095849201,
0.00027632813,-0.0037223698,0.0076897913,0.0049438955,-0.0012781106,-0.0025554695,0.0011127382,0.0038557965,-0.00044174249,0.0074038387,0.0058275455,-0.0067262992,-0.0010413672,-0.0025679511,
0.0014070592,0.00010521945,-0.00069875169,0.0014151545,0.0011586195,0.00015781493,-0.00019562339,-0.0011392363,0.0004459018,-0.0029241886,0.001086194,-0.0031759948,0.0019391928,-0.0037136862,
-0.00091866616,-0.0034223798,-0.0034149662,-0.0045598288,-0.00087750611,-0.00039120897,-0.00018449885,0.0033169083,-8.4952617e-05,0.0016891118,-0.00029220824,0.0024575701,0.00074671086,0.0027056556,
0.002686826,-0.001241092,-0.00061199375,0.00075990098,0.00054495179,-0.000304398,0.00068522652,0.00037970133,0.00089554275,-0.0025621952,0.00095537429,-0.0032979861,-0.00052161137,-0.00074962859,
0.0048271384,-0.00050928857,0.00022549766,-0.0083528265,0.0033961395,-0.0013715202,-0.00022813951,0.0028063239,0.00053887283,0.0017406097,0.00086900501,0.0043211207,-0.0079623801,0.0018762203,
-0.0028909015,0.0015055202,-5.2984309e-05,0.0011962996,-0.0064238655,0.00025304606,0.00055589159,-0.0019272442,0.00065368617,0.00049954394,-0.0011793334,-0.0010728411,-0.0062565769,-0.0052632383,
0.0032658051,0.00028256605,0.000588351,-0.002607744,0.00034687868,0.0023018188,0.0014184406,0.00091050169,0.00031817398,-0.0009306015,-0.00072919921,-0.0021984314,-0.0016234441,-0.0027793268,
-6.116013e-05,-0.0020638744,-0.0026205705,-0.00056799611,-0.001739984,-0.0006398641,-0.00018730181,1.6536696e-05,-0.0012594577,-0.0022669165,0.00039845453,-0.0032155956,0.00064537301,-0.0031894582,
0.005421379,0.004940497,-0.0016862409,-0.0013857145,0.0027790603,-0.00050609241,0.0010444783,0.0012946617,0.0034897032,-9.409201e-06,-0.00098571439,-0.00066671405,1.4023382e-05,0.0029045358,
-0.0070724552,-0.0058270435,0.0064614654,-0.00091111079,-0.0043687356,-0.0016926271,0.0027709884,-0.0018612814,7.6736212e-05,0.00076848136,0.0029886561,-0.0021415368,-0.0094406107,-0.0013837633,
0.0032368968,-0.0032466064,0.0045698641,-0.0029499687,0.0020508349,-0.00034507047,-3.7975067e-05,0.00079527591,-0.00091096006,-0.0023228933,0.0027224991,-0.00055364755,-0.0034064545,-0.0039348572,
0.00032000123,-0.00089572199,0.0018364025,-0.0010933202,-0.0044147423,0.00066223869,-0.00056209034,-0.00038684585,0.00057340428,0.003747882,0.0014858142,0.0013174922,0.0047550835,0.00080258269,
0.0016570943,0.0010128404,0.00042807683,-0.0026361707,-0.0018433397,0.00098913595,-0.0008657914,0.0011382149,-0.00087839519,0.0010150249,-0.0017228686,0.00015853477,-0.0019198161,-0.0019242602,
0.0030972254,-0.090064851,0.014298097,0.037023438,-0.022973603,0.00017082748,0.015864481,0.020839869,-0.026084326,-0.0092613229,0.053362628,0.017731527,0.04606872,-0.023502944,
0.018770937,-0.021017192,-0.00010398901,-0.0038413602,-0.023920972,-0.0067563621,-0.014644864,0.0027821897,-0.010372668,0.0043774919,0.090861194,-0.087611823,0.016292562,-0.022559351,
-0.029977401,-0.023744028,0.02306274,-0.033273111,0.03923936,0.0055378806,-0.00083306601,-0.00021184968,-0.00016873345,-0.018039692,0.009046115,-0.003676342,-0.039729873,0.055915826,
-0.022882377,-0.012915613,-0.012614373,0.035734685,-0.002910521,-0.0019705292,-0.0027702032,-0.015903275,-0.012064824,-0.012771508,0.0068085548,-0.00011437949,-0.027300195,-0.03477406,
-0.0029507365,0.024016732,-0.014283557,0.0010940871,-0.013445843,0.005812495,0.015371501,-0.0069017967,-0.0096590709,0.053685668,-0.0095724507,-0.05154167,-0.056560362,-0.029953259,
0.056925411,-0.025879846,-0.012322316,0.037405457,-0.028851848,-0.016686927,0.038079387,0.034911762,-0.010738963,0.087514088,0.017681891,-0.056737946,-0.0056439092,-0.03775409,
-0.0032789437,0.050777296,-0.019838996,0.12121483,0.010190575,-0.0034050277,0.0027030844,0.035859105,0.03845315,-0.042398622,-0.049635545,-0.014457774,0.15291198,-0.015406982,
0.010020106,-0.03101191,-0.0013152567,-0.032375813,-0.049757279,0.028166784,-0.0210847,0.026764929,0.0070953244,-0.015109483,0.042284624,-0.018364535,0.015395591,0.0092553238,
0.053963685,0.067157649,0.0025375287,-0.050642215,0.067914233,0.040317839,-0.030265805,-0.023221284,-0.017448291,0.014005029,-0.054310479,0.037886356,0.0029689358,0.0099236234,
-0.010694446,0.072492615,0.0055603446,0.044140139,-0.033050423,-0.0043025853,0.0210673,-0.012877099,0.019361992,0.0065802696,-0.045265491,-0.0053532353,-0.034779418,0.0012818165,
0.026484415,-0.11720015,0.041049377,-0.055870174,-0.029967118,-0.029043242,0.012066016,-0.043097704,-0.010090513,-0.020373495,0.035948428,-0.022503106,-0.054826608,-0.034550285,
-0.02010312,-0.013836345,0.018455655,0.043439922,-0.055471895,-0.0011761103,0.012171438,0.012180415,0.0012681983,0.013136682,0.040925775,-0.030251823,-0.018292938,-0.060103846,
-0.0038781417,-0.007690065,-9.1796568e-05,0.036394008,-0.0015936451,-0.0056595778,-0.0042742419,-0.024845248,0.0045000549,-0.022405519,0.031417937,0.020119378,0.0067134688,0.021207689,
-0.027699154,-4.8290327e-06,0.018013601,0.0065853137,0.011191782,0.020738672,-0.0044686167,-0.0057397013,0.0056906082,-0.022839474,0.012876639,0.016404314,0.047804142,0.0050792282,
0.026397863,-0.0052179782,0.11011709,-0.021060309,0.097583885,-0.045138144,0.0011903566,-0.031334701,0.022710113,-0.033290459,0.0065369523,0.064019923,-0.016344147,0.12999232,
-0.11782878,-0.097151965,0.095147619,0.29980379,0.20021459,-0.024451117,-0.12812491,0.052760724,-0.036529857,0.022588731,-0.26311757,0.29316003,0.64153496,-0.095567307,
-0.020014265,-0.0061399848,-0.0071850224,0.0075168563,-0.016225476,-0.0085234024,0.0016828476,0.0030547873,0.0026963629,0.015694734,0.0023760289,0.0022393882,-0.0062695029,0.01508853,
0.45425285,-0.46618949,-0.4180891,1.11491,-1.1627721,-0.02427577,0.17963825,0.30402977,-0.31222107,0.41659137,-0.33807795,-0.1583846,0.44571242,-1.0772754,
-0.004695484,-0.0037347915,-0.0010380241,0.0022607884,-0.0019468012,0.0074351221,-0.0021209329,-0.0036122738,0.0037294646,-0.0026602024,0.0031692388,-0.0007227574,0.019880523,-0.00027151467,
0.002742837,-0.0010268799,-0.0038012421,-0.014365814,0.0022287017,-0.001253699,0.0010462874,0.00080028508,-5.3684672e-06,-0.0018692878,0.0027121276,0.0048707593,-0.00731748,-0.0049132428,
-0.00035416911,0.00031839849,0.0014077348,0.00026316321,-0.0026155666,-0.00025253642,-0.0021411082,0.0027862217,-0.0021884177,0.00076637695,-0.002643328,0.0023998775,-0.0058493753,0.0010050673,
0.19892588,-0.062293406,-0.119198,-0.088689952,-0.046925424,-0.070410398,0.057111955,0.074250275,-0.056321333,0.0354615,0.068560245,-0.052964631,-0.063609736,-0.05783614,
-0.021589543,0.15083914,0.12310614,0.10629005,0.068315989,0.028067307,0.013689574,-0.0062678936,-0.023719763,0.095316087,-0.08175752,0.03605145,-0.029648681,0.00029644129,
-0.03478728,-0.034839096,-0.15470338,-0.26103599,0.47175685,0.080735096,-0.084931593,0.72174209,-0.090545456,0.1674517,0.027115717,-0.4678085,-0.20185391,0.65511729,
-0.083250548,0.032557324,0.076450503,-0.015110137,-0.006813488,0.031652191,-0.0079194204,-0.0560542,-0.010361057,0.0034214989,-0.032166535,0.054034772,-0.071003323,-0.0018147974,
-0.0183808,-0.09498232,-0.10463969,-0.026155776,-0.10469076,0.03898107,-0.0050829715,-0.0083945579,-0.037044857,-0.0074017983,0.078646555,-0.11761403,0.090204971,-0.10350918,
0.010775234,0.021415415,-0.017775495,-0.027316808,0.071507517,-0.020364741,0.0061560151,-0.0057832434,-0.011754418,-0.0062567334,-0.0084750496,-0.0061383829,-0.018861729,0.019885659,
0.019613632,-0.0050991678,0.0037461932,0.042155999,0.032448222,-0.020313934,-0.0079863881,0.039372673,-0.003125897,-0.0047427448,0.001281423,-0.039219972,0.0126262,0.0014105225,
0.030814381,-0.052912349,-0.018036875,-0.011456547,-0.018985322,-0.022941537,0.003865246,0.0044761134,-0.0099352457,0.0041174672,0.03340808,0.042746449,0.066264643,0.010434869,
-0.0057825302,-0.01445178,0.018483669,0.040257922,-0.036398838,0.011472916,-0.011113462,-0.0062855023,-0.00039056356,-0.01068102,-0.012772701,0.03633343,0.016055964,0.0039304266,
-0.001381468,0.028480655,0.032465108,0.012232561,0.040278073,0.028668808,-0.010922732,0.0008828436,0.0044276524,-0.021699368,-0.032983791,0.038376787,0.0094903519,0.0075589116,
0.0044227638,0.011756163,-0.014016201,0.0093152636,-0.0003560698,-0.00023419919,-0.0026824705,0.032153376,-0.0047150897,0.019963536,-0.017445018,0.0072892221,-0.019613597,0.00039732636,
-0.10326437,-0.025904465,-0.030988161,-0.15894006,-0.061476616,-0.029065641,-0.0042746066,-0.0098335617,0.0029071372,0.010718562,0.048278272,-0.018708014,-0.11072017,0.11529184,
-0.027001666,0.038616159,0.051207571,0.076879285,-0.018222148,-0.042154627,-0.0066736281,-0.045731422,0.021502247,0.027125737,0.030202679,-0.03456407,0.044859521,-0.0031467991,
0.066122312,-0.035890375,-0.032610953,0.017413818,-0.065622155,-0.0014972822,-0.016729904,0.1197525,0.0070643126,0.054679123,0.033208526,-0.05148508,0.040007164,-0.059466607,
0.016645836,-0.03393638,0.00032754173,0.0039603232,-0.027494505,-0.023401136,-0.0015231552,0.016795563,0.0025606055,-0.03035228,-0.0024599798,0.0094675694,0.05340869,-0.025786257,
-0.053139828,0.014939111,0.017366539,0.021766004,-0.064642462,0.02076912,0.0022084004,-0.020708476,0.013708144,0.0051066392,-0.0084706184,-0.027637435,-0.026456394,-0.010165205,
0.0052361839,-0.03000524,-0.049718039,-0.0369124,0.034976349,-0.017066135,0.0092084022,-0.027925568,-0.0037463901,-0.024826864,0.01091569,0.030116031,-4.8985903e-05,0.021806937,
-0.0029544153,0.00074811802,0.003064071,-0.0009409604,-0.0023446955,-0.00043186589,-0.00098885506,0.00023672162,0.00096999388,0.0015655865,0.00080395223,-0.0012576577,-0.0023373719,0.00052126669,
-0.0008906919,0.0035015387,0.003943139,0.0043113402,0.00033322798,-3.7986233e-05,-0.0013065904,-0.0024411198,0.00026840424,-0.00049568839,0.0021922958,0.0036132537,0.0081525078,0.0017402473,
0.0015162417,0.0008707696,0.00015984335,-0.00045151781,0.0019064659,0.0013382469,-0.0015443729,0.00044652085,0.00020946827,0.00054418977,-0.0010770543,0.0012057511,0.00037341271,0.00094858768,
-0.00095805498,-0.0001065812,-0.0010113363,-0.0011775212,0.00061478269,-5.4252485e-07,-0.00013217929,-0.00051825763,0.00045456629,-0.000641744,0.00011267957,-0.00033053041,-0.00011060187,0.0023583119,
0.00055854581,0.00075294933,-0.0021397925,0.0016958418,0.00038150415,-3.7839331e-05,-0.00065833753,0.00067066579,0.00020774832,0.0018912173,-0.00075773133,-0.0010824813,0.0011082169,-0.001639676,
0.0021259721,-0.0016848674,-0.002162841,0.005880843,-0.0037697774,-3.1696702e-05,0.0016025261,0.0040892098,-0.0010279954,0.001377645,-0.00080489242,-0.002962788,0.0053007355,0.00080872321,
-0.00045457389,0.0030687751,0.0033417086,-0.0019808595,0.00089368333,0.0010507964,0.00028039509,0.0025747461,-0.00018293378,0.00080231408,-0.0003317576,0.0035424053,-0.00077322779,0.00043662664,
0.001180607,0.0026641754,0.0014546753,-0.0011478408,0.0012767082,0.0023430717,-0.00065567042,-0.00053085016,-0.0006189653,0.00067572057,-0.002306483,0.0024124729,0.0020476466,0.0011082254,
-0.0018062523,-0.00073086887,-0.00062873801,0.0019644215,-0.0017011621,0.00034507737,-0.0028070139,0.0043220569,0.00081883609,0.0013939759,-0.00032222103,-0.0031708647,0.00385578,0.0016408647,
-0.0038229421,-0.00089912396,7.5148879e-05,-0.0016741517,-0.00037749191,-0.0010748272,0.00047368352,-0.0042771326,-0.00032258328,-0.0011532737,0.0013856711,-0.00071625921,-0.0035815757,-0.001774993,
-0.0014998247,-0.0030070565,-0.0057814166,-0.00055301432,-0.00020592894,-0.00027656067,0.00098322049,-0.0021849622,3.8797674e-05,-0.002413059,-0.0011635863,-0.0042672422,0.0017233914,-0.00020620489,
-0.0013040811,0.00011889492,-0.0003770595,0.0010971928,-0.00067235236,0.0020409931,-0.0011158126,9.9587664e-05,0.00038344785,-0.00069763708,-0.00082248887,0.00023621873,0.0022129139,0.00071067451,
-0.0015725293,0.00014470302,-0.0034571477,-0.0006339253,0.0012431414,-0.00040291771,0.00042194728,0.0004953138,-0.00046380707,0.00076171871,0.00079775168,-0.0019709382,-0.00060577663,0.0018954937,
-0.0022695367,-0.00019523973,0.0025319602,0.00059092387,0.00039060194,0.00052543299,-0.00080640813,-0.0028111528,0.00040581114,-0.0014564716,0.00052667161,0.0029684017,-0.00049089717,-0.00085657644,
-0.0028109058,-0.023891853,-0.049587871,-0.026490525,0.02770225,-0.027578209,0.013766555,-0.00032259158,-0.010296466,-0.030424158,-0.0043282935,-0.021438831,-0.018411335,-0.02194808,
-0.045855008,0.029312596,0.044811809,0.010044038,-0.015717511,-0.0090606503,2.7992186e-06,-0.021784691,-0.0071256857,0.029672108,-0.02036467,0.011200522,-0.02844126,0.050178101,
-0.015202335,-0.028318643,0.023006826,-0.0095612027,-0.029918609,-0.0057291508,-0.0029953476,-0.020579178,-0.009642184,-0.022156716,0.013561999,0.009872805,-0.025383909,-0.040095645,
0.0034957886,-0.0044541342,0.0082896665,0.023153151,-0.042300936,0.0098517675,0.0032960144,0.011929236,0.00010817437,0.012560226,-0.008911128,0.0058662221,0.0049388583,-0.024076713,
0.027599984,-0.013047789,0.012701276,0.021149224,0.0086832138,0.0030965056,-0.00012121045,0.007766949,-0.00029429144,-0.026315017,0.01259613,-0.0096431457,0.052780666,-0.00040887819,
0.03295183,0.028632762,0.010210108,0.032340702,0.024216993,-0.016663983,0.021608547,0.012551983,-0.0067412262,0.0067946418,-0.01220181,-0.023638165,0.038516257,0.00111726,
0.0091132816,0.014653907,0.039734676,-0.035883878,0.064002682,-0.026578771,-0.0064802699,0.027943457,-0.0069937709,-0.0037867468,-0.0029299694,-0.043067958,-0.066621642,0.027409844,
-0.0032637984,-0.0037137904,-0.0010879318,0.0056384633,-0.011245615,-0.0085077037,-0.001911416,-0.01766293,-0.0033846223,0.0053451906,0.0010207941,-0.01831968,0.013756307,-0.0091282964,
-0.029805885,-0.0070464713,0.067369331,-0.078617833,0.049378749,0.0028901999,-0.0090055516,-0.013354423,0.02238737,-0.03806731,0.053739023,0.068114817,0.005012209,0.035734489,
-0.014877851,-0.058782988,-0.012793633,-0.030574017,0.012232515,-0.0095739563,-0.003931261,-0.028353071,-0.0070085498,-0.006564664,0.063046402,-0.031379076,-0.002606869,-0.015078998,
0.0047327773,0.00498035,0.03933277,0.053023392,0.010781641,-0.019168232,0.0084639072,0.026521088,-0.0095626571,0.021701234,-0.0071359123,0.011561187,0.00080526655,0.050218251,
0.011921291,0.014384684,-0.02029462,-0.0060398594,0.026712636,-0.0065708196,0.0048313634,-0.003564719,0.005919733,0.0021093432,0.027861225,-0.022959714,-0.0051381181,0.018476664,
0.0058632055,0.0088364128,0.013770934,-0.0061546994,-0.0025468617,-0.010147294,0.01290819,0.0034627579,-0.0013312966,0.0071990816,-0.010745131,0.0086669303,-0.040381857,0.015232778,
0.055723253,-0.023061483,-0.033322574,-0.036416863,-0.01831903,-0.02122124,0.006931246,0.011383402,0.0050324755,0.0063951228,0.0013423116,-0.008753047,0.016021423,-0.028377134,
0.017913107,-0.00057546131,-0.04070304,0.058919856,0.12686423,-0.0030336096,-0.033942861,0.0077322163,0.003952849,-0.006159748,0.0037855477,0.0090218955,0.073930499,0.088911825,
0.20345055,-0.3271227,0.2287503,-0.16480951,0.039674368,0.082228831,-0.043983438,0.0060573498,0.1240977,-0.27087915,0.2136395,0.33461169,0.41107615,-0.10748215,
0.0045137197,-0.0050090733,-0.0082677394,0.00019495699,-0.00082696651,-0.00021555211,0.00032258872,0.00059747055,0.0045116829,0.0013454175,0.0002868609,0.0042396447,0.014670376,-0.003076893,
-0.029290721,-0.037947511,-0.13739659,-0.25176337,0.44530095,0.078421246,-0.078133811,0.71975015,-0.089728268,0.17130456,0.019772328,-0.45540107,-0.20009608,0.64553767,
-0.00061050996,-0.0047018693,-0.004878204,0.013351295,-0.019534851,-0.0053913758,-0.00099116762,-0.017078292,-0.004277603,-0.0044378854,-0.014847564,-0.0034296967,0.0089355441,-0.035817703,
0.0049057995,0.010495915,0.012105717,0.021359394,0.0050200289,0.0013784817,-0.0053949454,0.017756571,0.0092268595,-0.00040790848,0.001222277,-0.0097045511,0.010441144,0.0045945355,
0.00035771196,0.0020860645,0.0012557263,-0.0083198291,-0.00026835704,-0.0071801345,-0.00054584044,-0.014607211,-0.0014699554,-0.0009798723,0.0056163146,0.00075542074,-0.0033795737,-0.0051339448,
-0.11603643,0.19374449,0.13276656,0.21748749,-0.14658871,-0.08272516,0.075773011,-0.10700877,0.032682091,0.041387348,-0.082429063,0.11369106,-0.03734537,0.22908413,
-0.31063329,0.099416998,-0.30168392,0.059946612,-0.039184856,-0.032649038,-0.038352123,-0.29463208,-0.015788131,-0.0029936542,0.092303016,-0.16377571,-0.15869044,0.05195603,
-0.92910931,-0.17530874,0.32988228,0.41171597,-0.70849867,-0.024238693,-0.27075212,-0.43958688,-0.075904159,0.12205594,-0.018105602,0.35454155,-0.32628368,0.27504761,
0.015758278,-0.13596322,-0.078695872,-0.039623189,0.078188111,-0.003251935,-0.046558864,0.0072811477,0.021922812,0.010868152,0.011294193,-0.11529908,0.0046928479,0.0040232626,
0.13852953,-0.033288942,-0.16615595,0.024473743,-0.19795139,-0.061585953,0.16145718,0.22932491,-0.049050796,0.024191519,0.048813121,-0.36372756,-0.01623134,-0.1307269,
-0.0047832816,0.05210051,0.066287799,0.043037696,-0.087325879,0.022919811,0.0060247906,0.075628656,0.01035598,0.047957612,-0.018903171,0.067367788,0.023139277,0.071996402,
0.053754179,-0.016147125,-0.06937085,-0.051607289,0.038085198,-0.038763213,0.021854941,0.012510276,0.0020779804,-0.018588699,0.027334414,-0.09115171,0.071308378,-0.13976702,
-0.045937148,-0.018907903,0.11483494,-0.072775502,-0.027996829,-0.0067655762,0.020335299,-0.0024627801,0.016513451,-0.020292517,0.039251776,0.039371917,-0.040318376,-0.027168468,
-0.008009401,0.022189378,0.05549406,-0.04757625,0.025539203,0.11512788,-0.017117776,-0.021085014,0.011167577,-0.022985483,0.03612095,-0.017470641,0.071342221,-0.029286686,
0.061511405,-0.014414793,0.030627105,-0.013968631,0.067155048,-0.0016314198,0.001698671,0.091882815,-0.010665629,-0.0058474598,-0.037337905,-0.099333195,-0.0061593174,-0.010335987,
0.0017632624,0.04331299,0.0320891,-0.032443251,0.033837093,-0.0017072767,0.011472487,-0.069622736,-0.018896279,-0.021268605,0.01076263,0.019454998,-0.057084518,-0.010371341,
-0.059784811,-0.021681664,0.00023276715,0.068090179,0.028820234,-0.0096808668,-0.019126467,0.017493506,-0.034215328,-0.054072091,0.036068552,-0.076562836,0.14434769,-0.090258062,
0.014936337,0.051712131,0.020156048,-0.10396051,0.021630035,0.082137479,0.035123155,0.0084527521,0.011721631,0.024530664,-0.078279278,-0.04239766,-0.099751078,0.050469602,
0.012258236,0.065151259,-0.12771123,-0.18320253,0.065827921,0.045097586,0.0044814415,0.12018339,0.020276707,0.020692472,0.0042505743,-0.24260714,-0.0095265782,-0.047273145,
0.0042710034,-0.035846622,0.011580399,-0.003905924,0.10061368,0.012433711,0.020286556,0.006101174,-0.017095616,-0.035651463,-0.022877084,-0.034129533,-0.040031101,-0.029976843,
0.066633052,0.044658443,-0.077950084,0.084239,-0.12773906,0.0038219677,-0.0071866444,0.086674973,0.029152065,0.011479729,0.063522592,-0.10547388,0.058049988,0.012371373,
-0.033589848,-0.028438792,0.0090596784,-0.010356788,0.023159678,0.0096406561,-0.009661505,-0.0033212203,-0.005711261,-0.033148241,-0.045263416,-0.047347901,-0.044619794,0.057173106,
-0.00044808277,-0.0040465853,-0.004884717,-0.0010752235,0.0011187032,0.00050846065,-0.00034470031,0.0015511946,-0.00022337569,-0.0015953698,-0.0026257599,-0.0055974392,0.00050531779,0.0015090778,
0.0039205783,-0.0048826923,0.012741327,0.0020199148,-0.0079130121,0.0013333692,0.0037484232,0.0011002338,0.0024539545,-0.0016938125,-0.00030702831,0.0024853319,0.0068995531,-0.0081067768,
-0.0025739199,0.0013348024,0.0045744322,-0.0053262622,0.00053894983,0.0010517076,-0.0014916523,-0.0010643887,-0.0011129545,1.9636967e-05,0.00096843477,0.0057689895,-0.00076465294,0.005991104,
-0.0057845271,0.004092522,0.0059403477,0.00028130577,0.0037320206,0.0031249992,-0.00051029498,-0.0071857444,0.0003768696,-0.0036524207,0.0025737948,0.0050848031,0.0019033347,0.0021467626,
0.00072747604,-0.0040869173,-0.0038811268,0.0013163895,-0.00091795173,-0.0010145922,0.0023959743,0.003137436,-0.0011525238,-0.0010809529,-0.00014821939,-0.0011973553,-0.0020495069,0.00066162837,
0.0043178523,-0.0026635141,0.0003704775,-0.0012493892,-0.00089678028,0.00014230626,0.0024427227,-3.3866951e-05,-0.0010339317,-0.0042196444,0.0017404868,0.0026884644,0.0028476247,0.00098114894,
0.0010172982,0.0033512269,-0.00037602259,0.002890403,-0.0037323389,8.2780187e-05,0.00014295208,0.0072331193,0.001776969,0.0041282451,0.00025365489,-0.0059985911,0.00063506533,0.0027467251,
0.0028186332,0.00032543149,0.0056021977,-0.00091334669,0.0032140878,-0.00071070242,0.0014169358,-0.0045114188,0.0003468949,0.00096251449,6.702002e-05,0.0029859328,-0.0038695204,-0.00029063547,
-0.00099227968,-0.00036697826,-0.00015902088,-0.0053106785,0.0030336539,0.00045583287,0.00040151014,-0.0010444981,-0.00039396872,-0.0021531404,-0.0023599418,0.0024191402,-0.0069443966,0.0037745611,
0.0023691259,0.0019605535,-0.0027211083,0.0060966553,-0.0012016624,0.0048680555,0.0020235105,0.0087786998,0.0030100844,0.0024017963,-0.0078692907,-0.0057427491,0.0024137322,-0.0016470639,
0.0012246387,0.0012888211,0.00013121017,0.015834812,-0.0099393503,-0.0032247919,0.0001804436,0.0033416621,-0.00059148589,0.0036611742,-0.00066186126,0.0038979253,0.0040502995,-0.0087478987,
-0.0031336625,-0.0033335006,0.0062812728,-0.0069749569,0.0042573523,-0.00073768945,-0.0014147964,-0.0084920828,-0.00053968121,-0.0025435408,0.0055787242,0.0063766783,-0.002899446,0.0028224686,
-0.0059513867,0.0048585025,0.0067877502,-0.0016534967,0.0032893412,0.0027236205,-0.0035786983,-0.006252479,0.00085182682,-0.0045060145,0.0037009182,0.0031514186,2.4130068e-05,0.0056596771,
-0.0017644455,0.0014550208,0.0019770258,0.002265721,0.0014918322,0.0031167734,0.0010321378,-0.0015853624,-0.0010967388,0.00074838831,0.00022200509,0.0031725857,0.0011050052,0.0029107849,
-0.094672793,-0.0098420928,0.036895945,0.083381929,0.018271272,0.00345474,0.04699258,-0.12767173,0.011225667,-0.04741982,0.012690408,0.039600267,0.074622026,-0.092889921,
-0.044036484,-0.01114051,-0.069869478,-0.0072782963,-0.041785611,-0.025743598,0.048308311,0.00057234572,-0.0022692555,-0.019365414,-0.020568219,-0.038761363,-0.062487242,-0.023588114,
-0.015861515,-0.0092344778,-0.005855072,0.0094509204,-0.065937445,0.0058799083,0.014950143,0.012898283,-0.022452312,0.017063638,-0.021351462,-0.0020632831,-0.0047058867,-0.010955833,
0.040842395,-0.031807636,-0.071180293,-0.042270433,-0.069270484,0.0038743316,-0.0016688109,0.073549936,-0.010725577,0.038844715,-0.02027141,-0.036615626,-0.0042443759,-0.074237027,
-0.023121469,0.0051105211,-0.077661025,0.048371399,-0.078323697,-0.011146479,-0.0036772357,0.068899725,-0.013443879,0.030118134,-0.053378322,-0.072420723,0.018367891,-0.06904882,
-0.010103876,-0.038904604,0.017005166,-0.021037236,0.056775268,-0.0081770879,0.035770708,-0.035638456,-0.014071626,-0.035067564,-0.022543019,-0.007628311,-0.027527565,-0.08388034,
-0.016899608,0.031626056,0.10312597,-0.080839413,0.11344927,0.070182159,0.025366393,0.021968122,-0.0065037034,0.010383974,-0.018679338,0.050451046,-0.010224712,0.070350572,
0.010708343,0.036013554,-0.042100081,-0.0098234338,0.010721125,-0.011843964,-0.0017490353,-0.013890325,0.0033794081,0.027061263,0.00019328623,-0.009712658,0.017296294,0.012625437,
0.025029015,-0.0011838748,0.13933277,-0.13546828,0.067728476,0.033373024,-0.00041307807,-0.091828263,0.020501622,-0.0011772855,0.076561139,0.061572313,-0.16557639,0.01656707,
-0.024055492,0.063588794,0.069037593,-0.069586922,0.027636024,0.018344841,-0.017652515,-0.0027928542,0.0082019603,-0.049115818,-0.048491579,0.076349876,-0.027023808,0.057274563,
-0.034721712,0.016822213,0.035787079,-0.18239503,0.051998105,0.068674092,-0.024225292,-0.022853095,0.034332179,-0.094037801,-0.017604127,-0.055111754,-0.076886711,-0.0040915963,
0.018827825,0.011083075,-0.039957937,-0.0060327976,-0.053004951,-0.0039598499,0.015479358,0.088914162,-0.0036820479,0.030785783,-0.037106136,-0.029651445,0.0020493998,-0.025687951,
-0.00045488107,-0.018614365,-0.065410428,-0.019429321,-0.031390814,-0.017500841,0.014930896,0.0099934429,-0.0071243564,0.045079362,-0.010330854,-0.041579571,-0.00034503864,-0.080309938,
-0.029807867,-0.039303358,-0.083694115,0.037077389,-0.036356513,0.012217365,-0.0085894627,-0.020417463,0.0079133167,0.011206855,-0.01891039,-0.026185215,0.054099457,-0.0064056224,
0.039196918,0.025587586,-0.035865437,0.040543335,-0.020020036,-0.0056005734,-0.061218316,0.015666694,0.084891129,-0.029607227,-0.026683478,-0.04810335,0.072325421,0.0545491,
-0.22685301,-0.3416852,-0.065341971,0.44548685,1.1613376,-0.64930322,-0.047513336,-0.58260459,0.11412931,-0.61810829,0.46517386,0.74464057,0.36843957,0.5773861,
-0.0089106488,0.0012703292,-0.012291274,0.023829758,0.0041472813,-0.0016446814,0.0028539483,-0.0055652024,-0.0024975789,-0.0043987593,-0.007591041,-0.004799182,0.014284959,0.00017116598,
-0.90941097,-0.17588058,0.34823456,0.38572261,-0.65430303,-0.024922252,-0.23634336,-0.42934944,-0.074748515,0.11213488,-0.043682594,0.32752335,-0.30796105,0.23412654,
0.0014248247,0.0087809824,0.024952819,-0.023290161,-0.0025943149,0.012460229,-0.0017565681,-3.0979611e-05,-0.00055208574,-0.0072027234,-0.0062852774,0.0070297963,-0.017819146,0.0090607782,
-0.0038668673,0.011027073,0.026085945,0.0049535017,-0.0084197788,0.0032489749,0.0013607279,-0.036025665,0.00039833917,0.002658594,0.0070975791,0.0073881053,-0.012338992,-0.018803202,
0.0042740367,-0.0043029064,-0.0016413044,0.0054245216,0.0072823768,-0.008014195,0.0044150262,-0.00087945828,-0.0022297735,-5.1440865e-05,0.0048038233,0.0016374242,0.010544943,-0.0057843351,
0.4363595,-0.099275885,0.20128276,-0.078375401,-0.16220049,0.10249275,0.1423674,0.65985193,0.025819304,0.091969712,-0.099423768,0.090421442,0.086222775,-0.047314605,
0.0067159965,-0.13357873,0.007698894,0.12056492,0.095182695,-0.054439401,0.052561613,0.091311101,0.017741166,-0.0085721335,0.061427606,0.030132208,0.010512656,0.021790121,
1.1619037,0.0063779791,0.022787161,0.53028743,-0.27443952,0.14736607,0.25089959,0.37089829,0.083291999,0.14018484,0.05631368,0.065965881,0.71673607,-0.36692512,
0.103855,0.089705046,-0.1061799,0.2080503,-0.0671627,0.024046431,0.058292124,0.034855431,-0.016621096,0.074473147,-0.091157175,0.018333041,0.035315124,-0.081669164,
-0.081585152,0.26550739,-0.011949518,0.12541597,0.059493274,0.085198656,-0.036018362,-0.066347645,-0.044651026,0.040631022,-0.15683704,-0.11565356,-0.17667378,0.070636357,
0.056665417,0.074943288,-0.00032723714,0.031810638,-0.05272498,0.025247712,0.030793033,0.026501809,0.057831761,0.014352857,-0.045853077,-0.053605927,0.012638432,-0.12249025,
0.018600134,0.031188185,0.0083499547,0.025420567,0.023771278,0.04540109,-0.0024485484,0.02711727,-0.034955705,0.011354967,-0.056232839,-0.065175013,-0.017702198,0.012347037,
-0.00055692156,0.023811756,-0.017224551,-0.051149127,-0.046915442,-0.023426842,-0.033561932,-0.055505486,0.038295347,-0.053188763,0.066782558,-0.059489604,-0.055196515,-0.028569333,
0.002042457,0.024329523,-0.03759372,0.03381174,-0.014840313,0.0071325592,-0.022271596,0.021107799,-0.0089421468,0.024552188,-0.0016831721,-0.022768734,0.029295299,-0.068915188,
-0.015235625,0.048393348,0.023109266,-0.01815165,0.02233586,-0.010067796,-0.0057336112,-0.089972053,0.036336383,-0.033890072,-0.019240505,-0.0031877762,-0.056682681,0.0048671904,
0.00075263132,-0.055029007,-0.0095091909,0.032264031,0.034424111,0.003657114,0.0048566961,0.00042385946,0.0091555049,-0.0048413265,0.029574518,-0.006079161,0.060356366,-0.00080118963,
0.015930529,0.066039835,-0.052251852,-0.057293386,0.00092794139,0.01134258,-0.040052688,0.01985554,0.011748512,-0.0062549733,-0.018979569,-0.031048579,-0.063396562,0.0077917572,
-0.16358456,0.030801578,0.099411477,-0.049235138,0.031557927,0.012038882,-0.015281597,-0.066003375,-0.0055347748,-0.093839964,0.029669176,0.12032785,-0.042965253,0.16050773,
-0.07527873,0.19760609,0.11180662,0.10941512,-0.059230181,0.099985187,0.029667029,0.027735019,-0.039336389,0.00066019121,-0.1408575,-0.029068461,-0.031262133,-0.11349302,
0.072596421,0.050493989,0.056820344,-0.019463635,0.03939067,0.017308121,0.0038544282,0.012834837,-0.012329139,-0.012126648,-0.058255032,0.078644897,0.029142838,-0.045749232,
-0.062703118,0.12342956,0.09107539,-0.010123384,0.038759017,0.042532384,-0.031109771,-0.077808458,0.017901877,-0.045404931,-0.046020527,0.044392998,0.061143318,0.011955242,
0.048106306,0.0036547689,-0.011018887,0.012265033,0.026448975,0.059385905,0.010890134,-0.0096250848,0.017165684,-0.021337866,-0.016723399,0.00011250049,-0.019620831,0.0068192365,
-0.0046080743,-1.5146e-05,0.0036727759,0.0031097266,-0.0066904982,0.0014802556,0.0004535169,-0.0066326174,0.00045029587,-0.00067759069,0.00014417309,0.0059733741,0.0017123598,-0.00060508096,
-0.0056818886,-2.7827952e-05,0.00023212731,-0.00064672463,0.0011860754,0.0014888423,-0.00093515964,-0.0063934708,-0.0013312375,-0.00037998955,0.0013726317,-0.0052200584,-0.010019318,0.0027067075,
0.0027730227,0.0025315137,0.00073139531,-0.0010423314,-0.0018721613,-3.7441687e-05,0.0014622849,0.0072459419,0.0013739722,0.0027309193,0.00076523184,-0.0008552538,-0.001560004,0.003155778,
0.00049391324,0.00082662538,-0.0020442772,-0.0066533796,-0.0025954859,0.0018317346,-0.0011508499,0.0022468383,-0.00072739817,7.9127705e-05,0.002086653,-0.0021042209,-0.0036411492,-0.0012058671,
0.0022134068,-0.00062979707,9.4822904e-05,-0.0032721068,-0.00041260958,0.0013623871,0.00063711289,0.0024789447,0.00010112309,2.0687653e-05,-1.3534344e-05,0.0011805968,-0.002452973,-0.0016795195,
0.0031640277,-0.0035314109,-4.6170606e-05,-0.0041842772,-0.002150936,0.00057673991,-0.00033713936,0.014055953,-0.00073244237,-7.8354446e-05,-0.0025446679,-1.6574418e-06,0.0050570956,-0.0036845952,
-0.0032590886,0.0061376393,0.0045589948,-0.003101683,-0.00064364224,-0.0009244397,-0.00081684649,-0.011761603,0.0028101217,-0.0013571117,0.001530396,0.0020858285,-0.0032464364,-0.0025103858,
0.00052389161,-0.0012769425,0.0017596476,0.00133208,-0.00071750501,-0.00090274762,0.00085698629,0.0033418452,0.00053074308,0.0018217877,0.0024375883,0.0011371554,0.001952889,0.0030203071,
0.0039191923,0.0023032368,0.0025191809,0.0028793327,-0.00046933455,-0.00073644298,0.00095472485,0.0013639455,-0.0016308452,-1.0568234e-06,0.00058746585,0.0016736824,-0.0039778655,-0.0026785024,
-0.0047970422,0.0005540243,-0.0020096693,0.0020742913,-0.00062361857,-0.00011365918,-0.00050950617,-0.00034517954,0.00056538128,-0.00065330536,0.0050046948,0.0011182151,0.0014694902,0.0056475414,
0.0012373346,0.0019704903,0.0051031717,0.0050865813,-0.002902299,0.0027208821,-0.0008240196,0.0046650348,0.00063269684,0.00017204873,0.0055055078,0.0046372114,0.0049614296,-0.00013630809,
0.0020408088,-0.0013159069,0.0010682812,0.0023874998,0.0016028018,0.00089125623,0.0014052119,0.009467242,-0.0018754494,0.0012869628,-0.0027484372,0.0018525921,0.00086782705,0.004774165,
0.00040333465,0.0018778141,0.002668357,-0.0001616727,-0.0019205927,0.0012228297,-0.0003892948,-0.0070653416,0.00036636272,-0.0012090808,0.0017426506,-0.004532022,0.00073935868,-0.0030783711,
0.0025302092,7.2205139e-05,-0.0044320491,-0.00026079069,-0.0005715425,-0.0010086214,0.00063329042,0.0049491989,-0.00073512663,0.00030363548,-0.0027684674,-0.00060326794,-0.00058602086,0.00031031591,
0.062613599,-0.07059092,-0.026524951,-0.11853368,-0.039548078,-0.0167443,0.016428697,0.051354733,0.014156602,-0.019757182,0.019059314,0.019505189,-0.020933712,-0.051751238,
-0.053599087,0.050334085,-0.0091394611,-0.070681921,0.012392781,0.033353143,-0.019612779,-0.031655374,0.00705495,-0.041885348,-0.045351546,-0.056323095,-0.16802529,0.040789649,
-0.01883935,0.032289151,0.013898497,-0.015339094,-0.0079134579,0.00696469,-0.011361645,-0.024067924,0.013070285,0.0017636193,0.0042410996,0.024184266,-0.045743978,-0.0014857149,
-0.037358024,0.042089564,0.014960187,0.019719775,0.027649514,-0.0021390622,-0.0012979351,-0.022203373,0.0079665874,0.019979797,-0.019295799,0.014894997,-0.027496368,-0.01486579,
-0.056922547,0.0087168524,-0.0044806576,-0.024331658,0.040500178,0.0026811832,0.0046436842,-0.092294826,0.007624824,-0.048165499,0.001415535,-0.0025455227,-0.04676946,0.050732092,
0.09524959,-0.092622919,-0.037198748,-0.036426767,-0.0070114445,0.0065811137,0.011854392,0.16584088,0.015735634,0.002872237,0.020073369,-0.038129766,0.022607725,0.029463896,
-0.026530971,-0.009218246,0.095453384,0.097420319,0.058592953,-0.018225326,-0.018119079,-0.060613999,-0.019489452,-0.061928118,0.024538978,0.02299869,0.01851634,0.029401149,
0.061540565,0.022578091,-0.0011599569,-0.019747977,-0.011439864,-0.0010757549,0.0030630516,0.048967298,-0.0031204803,0.0094072669,-0.030326288,0.013900829,0.016524268,0.017148804,
-0.0051700341,-0.039035997,0.065448068,0.077743061,-0.054872743,0.029688599,0.020172168,-0.007089061,-0.028290358,0.037262549,-0.0047190715,-0.065169247,-0.066979452,-0.059984064,
0.01536101,0.0010227592,-0.0051715996,0.079102368,0.038041736,-0.022105554,-0.010987449,0.021954316,-0.01183745,-0.016173471,0.0091426853,-0.036252069,0.075079278,0.042606485,
0.0069574655,0.031588318,0.068976646,-0.027648737,-0.029617205,0.00010367814,0.022789435,0.014861304,-0.042223545,0.013973505,-0.031530034,0.092102884,-0.036774219,-0.0028193243,
0.039847713,0.012402328,-0.017600138,0.098836885,0.027002878,-0.019030407,0.031064219,-0.019768617,-0.0073126042,0.0078928046,-0.052797501,0.028404072,0.013850578,-0.022007763,
0.015899152,0.025109556,-0.025867997,-0.012022926,0.016914297,0.022239321,0.0039451995,0.0060375125,-0.0063164793,0.011323389,-0.029720834,0.028229949,0.024251313,-0.014600989,
0.010049179,0.01711782,0.0029097548,0.019962565,-0.073609173,-0.013733075,0.020652076,0.02909186,0.0043086658,-0.014580192,-0.010169184,-0.014047902,-0.035609681,-0.035981992,
-0.033816887,-0.0070525271,0.090932829,0.079544751,-0.024523819,0.032959123,-0.0092414962,-0.11584679,-0.00021882881,-0.0027194152,-0.0035276856,0.098117775,0.076915556,-0.02135119,
-0.032713029,-0.20647224,0.089757752,0.56308484,-0.076486098,0.074764884,0.4010719,0.36219336,-0.27698267,0.22658079,-0.24177456,-0.30681917,0.010997348,0.040028075,
0.0044402978,0.00073670666,0.0046564729,-0.0072943257,0.0028999497,0.0052039111,0.0031320203,-0.0034343427,0.0010396009,-0.0078355397,-0.0073481282,0.0042875712,-0.0022966434,-0.0072172146,
1.1273055,-0.001492449,0.0091430635,0.51378956,-0.24043873,0.12728492,0.22958321,0.36082097,0.084210128,0.11929517,0.073177757,0.055738423,0.6886911,-0.33007944,
0.0061197087,0.011174127,-0.014896974,-0.0078087508,0.0090896933,-0.0084747778,0.0037980099,0.0078887519,-0.0032674504,0.0036353105,-0.024379224,0.0054946707,0.0037347889,-0.0072897938,
-0.00031231181,-0.00032182593,0.006377728,-0.0054400612,0.0030089802,-0.0069136862,-0.0023819348,-0.017547989,-0.0033782418,-0.0069424571,-0.009506518,0.018102874,-0.0097585205,-0.014831405,
0.00010345306,0.0045818297,1.2078547e-05,-0.004571811,0.0073454817,0.0024513627,-0.0012785341,0.00066934312,-8.7967938e-05,-0.0034043254,0.0016605942,-0.0028630976,-0.00575993,-0.003008411,
-0.041629198,0.17055656,0.23889562,-0.14365699,0.062246483,0.12415092,-0.048529048,-0.0062188095,0.14611912,-0.056039764,0.21857289,0.14456912,-0.12595109,0.073773155,
-0.4654165,0.057534117,-0.10033009,0.20981478,-0.2530662,0.022175683,-0.070958186,-0.32526838,0.026559646,0.092159555,0.1624033,-0.15146032,-0.1325185,0.037859939,
-0.63124506,-0.13645182,0.30166675,-0.53223541,1.105137,-0.15659743,-0.2744117,-0.095742517,0.32024654,-0.43540057,-0.21798705,0.24437726,-0.63856139,0.3100806,
-0.080438874,-0.00416324,0.10914951,-0.039309756,0.031241615,-0.0053770099,-0.0098380917,-0.0738801,-0.016691927,0.0092784503,0.0023401178,0.01675225,-0.073772419,0.013315692,
0.22535724,-0.17561644,-0.0028154711,-0.051470526,-0.033248896,-0.050332384,0.044259646,0.18567068,0.039019985,0.0024623996,0.069347926,0.0018871586,0.19318667,-0.13017959,
0.074382309,-0.014560339,0.029221392,-0.050561396,0.054009607,-0.0042805309,0.015845938,0.075955676,-0.011095811,-0.026441867,0.05303207,0.027819282,0.033354048,0.012118846,
-0.074296842,-0.10205812,-0.021600303,0.012852466,-0.0903711,-0.048240763,-0.014108946,-0.083249054,-0.010042576,-0.05117464,0.059693011,0.011116675,0.013289983,0.00244965,
-0.0011298159,0.030274807,0.045411375,-0.0062223692,0.060294027,0.025208954,0.017562158,0.068271102,-0.0051690302,0.022387128,0.056132623,-0.0033205751,0.02081731,0.095148301,
0.015156468,-0.0096770768,-0.019142485,0.01498062,-0.041480812,0.017875313,0.022714903,-0.0079253341,-0.0063617339,0.0057608571,0.028405492,-0.028114277,0.041590254,0.058014156,
0.064501223,-0.045841956,-0.0010880581,-0.0011964982,-0.013166709,-0.0089183415,0.025087304,0.071703191,-0.016051027,-0.0046311453,0.015002757,0.002378487,0.034317804,0.030401016,
-0.025129226,0.043242561,-0.025247498,-0.015703183,0.036001807,-0.010755961,-0.014205254,-0.054769701,-0.0066426296,-0.018276739,-0.0071674697,0.0009316726,-0.015480179,-0.018882043,
-0.0045658926,-2.4020027e-05,0.062978085,-0.035822036,0.11111666,0.00020437689,0.03795058,0.042450309,-0.022179296,-0.066819733,-0.0033588512,-0.052664888,-0.056586843,0.010209501,
0.0661101,0.048723052,-0.059511784,-0.0021636676,-0.084296651,-0.011567791,0.01790081,0.063571926,-0.0084115258,0.12640816,0.0057232346,-0.090952473,0.0021080842,-0.046042651,
0.0057608762,-0.11204478,-0.020620341,-0.014412434,0.055047162,-0.097523743,0.0016612318,-0.083424209,0.014368986,-0.18210162,0.046476114,0.085329177,0.12467907,0.02756887,
0.016861584,-0.083240051,0.0033364246,-0.029723268,-0.015592827,0.0073106213,0.002687776,0.097656011,0.023510324,0.01352514,0.05263904,-0.10372752,0.026287677,0.073676987,
0.087814719,-0.087026668,-0.083646777,0.068567787,-0.064046538,0.021625763,0.030103398,0.082539708,0.0021170527,0.0024406136,0.06127316,-0.057155416,0.085285752,0.010463778,
-0.037638845,-0.080112467,0.037755052,-0.027245976,0.037197597,-0.015589742,-0.0060893718,0.024794774,0.021088343,0.0041065516,0.02303033,-0.0072268551,0.019424121,-0.0098411066,
-0.0026607413,0.0032594844,-6.4383872e-05,-6.2948293e-05,0.0018884256,-0.0019795544,0.0006851417,-0.0029114799,0.00077921235,0.00095187902,0.0012412093,0.00016887661,-0.0049072719,0.0012331827,
0.0030639857,0.0070056816,-0.0048862209,0.0057209558,0.0035249343,-0.0031347004,0.0015245205,0.001054037,-0.002838372,0.0011362932,0.00060728667,0.00094194638,0.0088298959,-0.0010705403,
0.0010748591,0.0015396823,-0.0012591184,0.00033358762,0.0021294286,0.00047497621,0.00020110251,-0.0019577672,0.0017660076,-0.0010314775,-0.0030203888,0.003302341,0.0028299643,-0.002040342,
-0.0044125867,0.00102787,9.189753e-05,0.0013175063,-0.00034018118,-0.00073367169,-0.002041716,-0.0056541311,-0.00085087351,-0.0026400157,-0.00011380905,0.00045986905,0.0023688148,0.0014352014,
0.00084504344,-0.0024599945,-0.0018655968,0.0036150444,-0.0016806242,0.0003844052,-0.00035098055,-0.00050914832,0.00047469731,0.001981509,0.0010144491,-0.0026253745,0.0053210788,0.0016117417,
0.00017094521,0.0019959731,-0.00049224455,0.0020527074,-0.0032259579,0.0010403629,-0.00034973213,0.00064945235,0.001825067,0.0005524788,-0.00030562786,-0.0048925766,0.0022672266,-0.0020454369,
0.0075123105,-0.0053654167,0.0017277539,-0.0053284887,0.0019026929,-8.3635113e-05,0.0024558555,0.00600871,0.00072852728,-0.002978667,0.00050343619,0.0034345709,-0.0010242855,0.0031932503,
0.00083321048,0.0011908441,-0.0014923531,-0.0016168598,0.0029546565,0.0015367933,-0.0010142367,0.00017685678,0.00036046988,-0.00337003,-0.00081122485,0.0020031169,0.0035106811,-0.0020737111,
0.002055638,0.0041489891,-0.0010155328,-0.0056628356,-0.004130908,0.0025095631,-8.6763797e-05,-0.00030711833,0.0014912384,-0.0017924794,-0.00038542348,0.0036066494,0.0072710189,0.0038529805,
0.0015176088,-0.0045184754,-0.002637668,0.00064527654,-0.0038073823,0.00053504733,0.0012172167,0.0027254532,-0.00078434984,0.0042860074,-0.0032655868,-0.0012775035,-0.0030913972,-0.0076357662,
-0.0010461426,0.0041999894,-0.0063362294,0.0012322938,-0.0016208359,0.0014067566,-0.0010507682,0.0054376052,-0.00042175295,-0.00029900655,-0.0080731876,-0.0047109777,-0.0025881927,0.00044304092,
-0.0034020298,0.0042825499,-0.0059262998,0.0037185686,0.0021555491,0.0008913224,-0.0016385572,-0.0025264148,0.00091532616,-0.00043270182,-0.0007322709,-0.0031871588,0.0060093636,-0.00139551,
-0.00096342937,-0.000881368,-0.0033800987,-0.0023973781,-0.00052494372,0.0017477311,-0.00099162856,0.0018428273,0.00072737232,0.0012840929,-0.0031276715,0.0007171547,-0.0018186679,0.0034250889,
0.00052460673,-0.00078518077,0.0027269975,-0.0028915976,-0.0010167512,-0.00042184534,0.00034151651,0.0013679981,0.00094254636,-0.0014842798,0.0010711397,0.00018389597,-0.0022132415,0.00075002494,
-0.059872026,-0.0092295107,0.040010687,0.14923392,0.0084420853,0.010811496,-0.036392625,-0.043243335,0.0016546645,0.026467531,-0.018281998,-0.010772251,0.028407033,0.10587951,
0.037927512,-0.036772724,0.056783917,0.10191687,-0.10680666,-0.016611612,0.013100502,0.033505,-0.0097585951,0.030141675,0.059294651,0.024037608,0.11866983,-0.015275565,
-0.0075007657,-0.04032026,-0.041118387,-0.00036265365,-0.036541662,-0.0052981873,0.021537923,0.045069288,-0.011184975,0.010425006,0.0071290856,-0.053932825,-0.055093409,0.0026755606,
0.028370821,-0.04962539,-0.031979354,-0.057054356,0.0097579957,-0.0017002735,0.0042744142,-0.00055259075,-0.005172942,-0.0070103397,0.016481868,-0.017228,-0.026353264,-0.037861664,
0.079946534,-0.0098807707,-0.024831205,0.038696158,-0.015669153,-0.010055468,0.0095623389,0.056327891,0.0017157491,0.014154387,0.00362076,0.04904285,0.057914087,-0.070605118,
-0.026721285,0.051117951,0.042047702,0.075356577,0.053866863,0.00046161116,-0.018131816,-0.058492613,0.013159455,-0.0089917482,-0.024253587,0.073463788,0.092150356,-0.025153807,
0.11867864,-0.017621395,-0.15944115,-0.14470794,-0.096093892,0.014644679,0.01759914,0.096366599,-0.0096987103,0.058356964,-0.02756255,-0.079300018,0.0043595743,0.01280114,
-0.017196946,-0.036285922,-0.0077569537,0.040308621,0.001776288,-0.0039060921,0.011614749,0.0039669032,-0.0088256085,0.00026239767,0.019727998,-0.015230469,-0.054738866,-0.014114102,
0.10128615,-0.027650483,-0.031509053,-0.044261018,0.077604465,-0.0076811562,-0.055784697,-0.028519221,0.020949267,-0.063192052,0.0061880316,0.10921694,0.10549021,0.083233105,
-0.0034147754,0.0077519842,-0.0053103255,-0.062581129,-0.071246805,-0.022542781,-0.0051567178,-0.034887446,0.020395019,0.012598931,0.013992788,0.042377503,-0.11582237,-0.010159629,
-0.072900032,-0.076975982,-0.081616292,-0.2499464,-0.031127142,0.021364753,-0.025396007,-0.014294237,-0.013133687,-0.040355211,0.072832321,-0.041226094,-0.17472728,0.082452696,
0.032752096,-0.0091529706,0.054030397,0.023085089,-0.032568597,-0.033919207,0.0076520474,0.022039717,-0.0091694722,0.027504201,0.032891837,0.01039363,0.0039107099,-0.0090822514,
-0.00047913994,-0.0097026912,0.04115239,0.059009876,0.0048467215,-0.011859306,-0.0078083882,-0.059575911,0.010213281,-0.014223172,0.048055938,0.0070103603,0.072135126,0.006416556,
-0.011158458,0.0097187007,-0.019211865,-0.091555678,0.10297646,-0.026153035,-0.015857614,-0.04136131,-0.010506247,-0.039990065,0.026199764,0.0049907439,-0.083596826,0.062436455,
0.047884623,0.034582126,-0.010953658,-0.029499345,0.042087834,0.024406711,-0.017366566,0.0038367341,0.018755138,0.057450804,-0.045618744,-0.019311733,-0.038958507,0.029211429,
0.076250881,0.059112655,-0.10078673,-0.41612163,0.058526853,-0.073331829,-0.077121681,0.11464937,0.086330651,-0.22532011,0.0097649612,-0.15383878,0.048284863,0.037161728,
0.00087631128,-0.0032444253,-0.0050822192,0.0011202705,-0.0026969954,-0.0028120423,-0.00034558247,0.0088979826,0.00053370246,0.0062463896,0.0041653651,-0.0080225669,0.0069863018,0.0023736223,
-0.62910607,-0.11925213,0.30430465,-0.50820348,1.098429,-0.15343995,-0.26968843,-0.097803915,0.31436433,-0.42078062,-0.21298997,0.24778447,-0.61131635,0.31933161,
-0.003253647,-0.0059183528,-0.0087557766,-0.0061246214,-0.00085785002,0.0019866643,0.002585463,0.0069412353,0.0042634051,0.0024880486,0.0059968397,-0.0060708592,-0.00052610834,0.0063000173,
0.00077178692,0.0047541632,-0.0034542283,0.0042057897,0.0011272261,0.0032454863,0.0011941576,0.0016330913,-0.0010451334,0.006350779,-0.0027157814,-0.0045722728,0.0030185183,-0.0032483905,
-0.00023760157,0.0018348809,-0.0035378212,-0.0062901772,0.0020818499,0.00045451711,-0.00058581089,-0.00061108866,-0.00061773182,-0.0023963119,-0.00076778841,-0.00057431088,-0.00262196,-0.0011784809,
-0.044947119,-0.0320443,-0.34765951,-0.20310885,0.051335867,-0.24068066,0.080409047,-0.12593607,-0.13256581,0.071046156,-0.044744712,-0.091735858,-0.1858502,-0.062167687,
0.22410068,-0.066010233,-0.091674945,0.17152921,-0.036442971,-0.023876509,-0.0017154696,0.12415016,0.11733201,0.035522886,-0.037239182,-0.044083835,0.35389119,0.16068202,
-0.58451537,-0.10234477,0.24583709,-0.065162954,-0.39553379,0.45405618,-0.64086053,0.062152411,-0.090412053,0.14491306,-0.13175543,0.14027492,-0.63633338,-0.11702824,
0.033351787,-0.030991888,-0.028770276,-0.020171744,0.00082971393,0.029063426,0.026618067,0.067333175,0.0063621078,-0.0034624978,-0.013181823,-0.081165161,0.025253764,-0.028580167,
0.025160531,-0.045781305,-0.10009901,0.11645344,0.0028269078,-0.088646443,0.027523336,0.1773474,-0.060321289,0.016887345,-0.0050546329,-0.098945776,0.072456602,-0.072234198,
-0.011603456,0.08659056,-0.03870857,0.078195388,-0.012490485,-0.077403151,0.0088850573,-0.0027244666,-0.0072537657,0.029063075,-0.026289296,-0.030306176,0.0010353505,0.028302913,
-0.066120913,-0.07440689,-0.06381833,0.0045130308,0.0031439596,0.046959723,-0.048632047,0.033072954,-0.015994375,0.0068100158,0.01678914,-0.050424229,0.0032306621,-0.00065313335,
-0.029482203,0.019182625,-0.012150654,0.03979322,-0.004645778,-0.034889213,0.064838169,-0.03403913,-0.015910722,-0.00029855012,0.0085961329,0.015353514,0.015005197,0.022581972,
0.013225808,0.027303824,0.01571764,0.024117094,-0.019203131,0.029323522,0.0035564864,0.015753634,-0.0042637864,-0.0082880083,-0.028943339,0.034145507,0.021284321,0.00016288215,
-0.034687892,0.00036142,-0.076889776,-0.017265475,0.014051237,-0.036911168,-0.0099657,0.01122495,-0.033851234,0.01486649,-0.050116062,0.020409369,-0.085300041,0.0013987602,
-0.012299669,0.030558931,-0.0018212104,0.061183423,0.010175181,0.011291602,0.0011695171,-0.029836187,0.017873729,-0.0090175955,-0.010613504,-0.011046152,0.055919798,-0.016061958,
-0.069875329,0.0086826465,-0.064734697,-0.13956148,0.079536826,0.0036128769,-0.021553138,-0.02798278,-0.041892345,0.023527795,0.007262324,-0.0098615035,-0.051953409,0.10862775,
-0.04623394,0.045932886,-0.055212563,0.027192027,-0.0076183878,-0.012787262,0.016182208,-0.011876701,0.02128054,0.033763168,-0.010967316,-0.026256945,0.018665776,0.039082219,
0.0095638267,0.074275474,-0.14938971,0.059633061,0.0037674269,0.012477731,0.012330936,0.16666327,-0.01972636,0.086416567,-0.1013413,-0.074957416,0.053049971,-0.052432755,
-0.017194642,-0.0020614486,-0.047233898,0.038641703,-0.037773738,0.047660696,-0.0039010855,0.032292306,0.0009681246,0.033912335,0.015237965,-0.075473335,0.030947579,0.015179271,
0.026116729,-0.022986811,0.010864891,0.0019718674,0.0096071503,-0.049635116,0.018770307,0.022617776,0.00070811069,-0.0512319,-0.022204584,0.033627165,-0.0015617556,0.0088326541,
-0.040047311,0.022914118,-0.022849036,-0.019670759,-0.062709126,0.012907487,-0.043353423,0.0020289742,-0.0073509286,0.0035410042,0.019704882,-0.052596175,-0.0055151086,0.018767907,
-0.0010434142,0.00041522981,0.00026649356,0.0013858109,0.0018889523,-0.00034428825,-0.00052846264,-0.00019102469,-2.202098e-05,-0.00039847865,0.0010959268,-0.00097916772,0.0032026992,0.0024603017,
0.001499106,-0.00065652676,0.0019198701,-0.0046420193,-0.00056516943,0.00050055012,0.00068075588,-0.0048981648,4.5874893e-05,-0.00069685749,-0.00037126184,0.0011442889,-0.0022728265,-0.0023920216,
0.00039484936,0.00011049451,0.001775934,-0.0062393954,0.003056789,0.0028138844,0.00021667236,-0.0038187277,-3.7846949e-05,-0.00037417186,0.0019074793,0.0013956306,-0.0013248335,0.00053901311,
-0.00070190225,-0.00052184855,0.0033466674,0.0013426051,0.0034318245,-0.0017680547,9.9814798e-05,-0.0034835971,-0.0003361572,-0.003582553,0.0016838891,0.0068217143,0.0012476992,0.0008399875,
-0.00098996821,-0.0014029277,4.2978059e-05,0.0010401652,-0.0011610145,0.00022864964,0.00083364066,-0.0015387591,0.0002976344,7.7158201e-06,-0.00039535636,0.0004521727,0.0021517383,-0.00027113411,
-0.00076852036,-0.0018750697,-0.00014420664,-0.0021568988,-0.0022789872,-0.0022334235,0.00071968245,-0.00085056218,-3.217328e-05,-0.00029010218,0.00089351837,-0.002451801,-0.00023861231,0.0020241626,
-0.00039785091,-0.00069795207,-0.00092814538,0.0040562986,-0.0016036418,-0.0011120136,-0.00063652229,0.00080730796,-0.00037764646,0.00037516134,0.00090841784,0.0011125144,0.0029162816,-0.00015013963,
0.00079008156,-0.00031065548,0.00023938405,-0.0054424751,0.002271413,0.00038933867,0.00026111706,0.00059158979,-0.00059210283,-0.00033794792,-0.0011787411,0.0027796696,-0.0047550271,0.00019461712,
-0.00038134334,0.0015743406,0.0083909292,0.0010686573,0.0042066535,-0.00047618534,0.00039895765,-0.0050908403,0.00059462697,-0.0022725998,0.0011236032,0.0032177781,0.0030949111,3.8319171e-05,
0.0020614833,0.00093190338,0.0038694285,0.005783039,-0.0033370952,0.0010650659,-0.00013054101,0.004578837,0.0016955404,0.0041465767,-0.001174436,-0.0016160933,0.00086619373,0.00056536086,
-0.0017652145,-0.0024354546,-0.0023687062,-0.0057064175,0.0027763948,-0.0029449737,0.00024122451,-0.0014736771,-0.0020915486,-0.0015041253,-0.0013588455,0.0013725268,-0.0082025363,-0.0037586144,
-0.0024713447,-0.0027432138,0.0013240549,-0.0099982206,0.0040036861,0.00098863497,-0.0013065666,-0.0039176009,-0.00013959956,-0.0048126844,0.0035045867,0.0038169921,-0.0036423453,0.0017927533,
-0.0017597025,0.0023807381,0.0016834638,0.0012864995,0.00027046514,-0.0010472789,-0.0015643938,-0.00048084978,-0.0013616892,0.00087212986,-0.0015662152,0.0004623485,-0.00019259161,0.00078274554,
-0.0012009106,-0.0015063441,-0.0012149777,0.0026203939,0.0013145938,0.0013071842,9.738822e-05,-0.00073894081,-0.00017810515,-0.0018762006,0.0010653371,-0.0012967667,0.0018156112,-0.00038199883,
-0.002409102,0.006008286,0.017498951,0.038768885,0.031343181,-0.0090371919,0.014985055,-0.076484431,0.014659977,-0.0043172288,0.024465167,0.026408835,0.037165728,-0.064880745,
0.021822794,-0.020034002,-0.0063434733,0.0499385,0.0093215456,-0.032500259,0.033386864,0.053736837,-0.027406443,0.0089693285,0.0068618075,0.051695953,0.00057632633,0.011184918,
-0.00062194026,0.0023251523,-0.032802589,0.034505879,-0.020677677,-0.0087394311,0.0053071471,-0.017548397,-0.010416579,-0.0098647807,-0.01499184,-0.013563076,-0.0036947693,0.018634648,
0.024355102,-0.0088320564,-0.037746034,0.0017289723,-0.0035787484,-0.0071414095,-0.0044656134,0.052356636,0.0042086686,0.012390249,0.010121547,-0.035114898,0.015980862,0.025431162,
-0.0070022719,0.010587899,-0.0065552372,0.020238108,-0.0073027254,0.0056409179,-0.0082790752,0.049339365,-0.013555978,0.029319762,-0.0070908816,-0.0046233685,0.001709592,0.026233943,
0.044339781,-0.032649524,-0.017146083,0.0429521,0.036077903,0.001848811,0.026552006,0.033849649,-0.0010874969,0.002841873,0.011551945,-0.029287032,0.03389259,-0.06638674,
0.092085144,0.036005073,0.016705447,0.0046086322,-0.00083138549,0.011568145,0.038695245,0.062276326,0.019031826,0.032782116,-0.054246734,-0.0012251789,0.050714944,-0.059017657,
-0.022322054,-0.0030789519,0.019719148,-0.11367591,-0.0091686508,0.0094652573,0.003331367,-0.0041842371,-0.0047445221,-0.0069128148,0.026379073,-0.0030605715,-0.11452037,0.015701979,
0.085254403,0.0014464825,-0.085732265,0.018145867,-0.014986421,-0.010009359,0.014390933,0.076846905,0.025354294,0.075590354,-0.043135468,-0.014670759,-0.05185712,0.058281193,
-0.026623358,0.037647226,0.059029685,0.0091212685,0.019500325,0.023585122,-0.027702791,-0.013053677,0.0055107041,-0.015166506,-0.012902909,0.058068911,0.059202151,0.028990997,
0.017946886,-0.0025857567,0.067684894,-0.056665617,0.0066888505,0.04216216,-0.027040021,0.040809501,0.0028985643,0.011057688,-0.03002482,0.034625432,-0.020114018,0.012366832,
-0.020842167,0.0057837919,0.00097346231,0.022213198,0.004194055,-0.0081100983,0.022749043,-0.0011387395,-0.0049565489,0.018625059,-0.018293622,-0.013017834,0.024174508,-0.039478974,
0.0087741092,0.026445644,-0.030236637,-0.0016843443,-0.0014669187,0.0020792094,0.0015804742,0.01190462,0.0031441796,0.0091342525,0.015180737,-0.041167396,0.027072349,0.0047066956,
0.0095652558,0.0033874003,-0.024194394,-0.014186276,0.020420116,-0.0042512356,-0.0075168541,-0.034712616,-0.020829511,0.012306755,0.0021923957,-0.00087203513,0.010382867,-0.025982713,
0.009471743,-0.0023875352,-0.031557986,0.058152428,0.022474019,-0.023115908,0.035426887,-0.0092618374,0.0093797202,-0.011479042,-0.017119682,-0.010951326,-0.015399745,0.041939638,
0.25063876,0.21298004,-0.12603099,0.73962574,-0.34910225,-0.129694,0.073342403,0.48742333,-0.0093599621,0.16226855,-0.16712708,0.037877262,1.1082505,-0.53008219,
0.0028136489,0.00040536377,0.0019272497,0.004073208,-0.0089552942,-0.0033197074,0.00093528814,0.0070168746,-0.0053778658,0.0041256829,-0.0046426394,-0.0031969766,0.0034816163,-0.0060525314,
-0.56512117,-0.098718271,0.26009998,-0.062117053,-0.39275474,0.46123945,-0.61148788,0.079686406,-0.088499262,0.14182601,-0.14015422,0.15121982,-0.61309806,-0.14061371,
0.0079223966,0.0054165661,-0.011564747,-0.017729868,-0.0025599897,0.00090953808,-8.9346775e-05,0.0044745906,-0.0024616841,0.0034083422,-0.0016618607,-0.00035081927,-0.00072734536,-0.0069604303,
0.0026036098,-0.0041568932,0.012716547,-0.0043518187,-0.0056275189,0.007364043,0.0034948325,0.003567217,0.0060070018,0.0024885727,0.00061709186,0.0047913181,0.00075249298,-0.0017548646,
0.0021106545,0.0033230729,-0.0013853378,-0.00030740479,0.0042633854,-0.0070278788,0.00025912465,0.0010517429,-0.00029696365,0.00058397297,-0.00098255538,0.00096121781,0.0082563091,-0.0071494067,
0.43117735,-0.17438783,-0.43198722,-0.16633847,-0.32957411,-0.18089681,0.15448798,0.50367234,-0.10457637,0.2668333,-0.27494361,-0.29139703,-0.37043293,-0.34860883,
-0.01749052,-0.083738789,0.044211472,0.37940548,0.059421543,-0.10216937,0.039146926,0.21304801,-0.033069751,0.034390541,-0.085577892,0.12656185,0.023669717,0.1565695,
0.24365857,0.080789763,0.5465494,0.23253848,-0.060045847,-0.11928976,0.13100314,-0.29094306,0.16641814,-0.10216847,0.14094779,0.70402391,0.53013687,-0.020641654,
-0.030311103,-0.099364889,-0.0087809232,-0.0092596261,-0.062777291,-0.020548101,-0.011326238,0.04067527,0.00097723522,0.0047989167,0.0090785529,-0.024149492,0.14785137,-0.018865004,
0.073014957,0.067465555,0.057193256,0.13456954,0.096539721,0.0090708239,0.04095712,-0.033780872,0.013252134,-0.021680698,-0.064371129,0.075554656,0.13777511,0.0668455,
0.036583072,-0.021658735,-0.11146944,-0.021223444,-0.077693634,0.013204665,-0.022163354,0.13553502,-0.0026548679,0.072576593,-0.02627244,-0.2101486,0.057193268,-0.074220994,
-0.041892011,0.032189541,0.057013305,-0.033401891,0.068081837,0.0048359863,-0.022884257,-0.087141187,0.011013274,-0.084883238,0.025004438,0.10838276,0.036398584,0.053640876,
0.054837845,-0.0094418758,-0.063481502,-0.0094265696,0.039387302,-0.032379346,-0.0014490716,0.10667557,0.007441062,0.03486706,-0.028417501,-0.066729441,-0.048226556,-0.027726069,
0.05014916,0.0035226637,-0.0073711365,0.022024825,0.010098236,-0.026992726,0.016078606,0.023019554,-0.0024019359,0.021383343,-0.009785137,-0.015980039,0.0096079923,-0.029601474,
-0.046103055,-0.010257413,-0.043554309,-0.07750301,-0.041492022,-0.0231934,-0.011860522,-0.029638773,0.016704426,0.0071314674,0.040468146,-0.038355437,-0.077973395,-0.007419853,
0.030517245,-0.0047194546,0.09283149,0.012040035,-0.010124372,0.0081833617,0.01134877,-0.008644879,-0.0028354892,3.7493842e-05,-0.004060663,0.059922297,-0.0050668493,0.020487046,
-0.0061661072,-0.03731386,-0.13535095,-0.06346635,-0.0067080273,-0.025833515,-0.017158172,0.081623644,0.021340395,0.0017361825,0.01018054,0.021482442,0.033555702,-0.00047840551,
0.099691232,-0.0014100066,-0.043618163,-0.031875585,-0.041171162,0.02755077,0.025552011,0.062279985,-0.0098423096,0.084232395,0.042995587,-0.066426913,0.10857833,-0.027659442,
0.051904276,0.069462194,-0.10363356,0.033925174,-0.055036713,-0.0055080497,0.020112359,0.0031847004,0.030613766,0.0027020933,-0.092495168,0.016739839,0.088654276,-0.078648695,
0.058129913,0.031674418,0.17517169,-0.030817193,0.088257144,0.028528211,-0.0043204726,-0.035891002,0.057090611,-0.057430955,0.042289023,0.082439448,0.029707044,0.0067517101,
0.045647392,-0.045422286,-0.18530494,-0.028744893,0.0076921321,-0.032227217,0.009520669,0.042922974,-0.034200865,0.046138289,-0.011688943,-0.037372226,0.003503041,-0.05737698,
-0.024958131,0.0039372821,0.084346316,-0.018471043,0.11285413,-0.049498073,-0.017159148,-0.03223674,0.032375764,-0.078132347,0.074140935,-0.0094111782,-0.034603757,0.033695546,
0.0019774823,-0.0020626446,-0.0034532727,-0.0015684706,-0.0014302922,0.00076112834,0.00086251656,0.0023927071,-4.0042446e-05,-0.0003283031,0.0013545803,-0.0015879931,-0.0023385353,0.0040708113,
-0.00017799209,-0.0048031458,-0.0079908443,-0.0031371914,0.0034647172,0.0020518049,-0.00067750513,-0.0012102072,-0.0030320263,-0.0027460499,0.00024405025,-0.0040296281,-0.0032958462,0.0029185503,
-0.00031937966,-0.00088281597,0.0018635275,9.3680577e-05,-0.0040566226,-0.0023556742,0.00015385944,0.0015616831,-0.0018945547,0.00041525879,0.0015767882,-0.0027351305,0.000813781,-0.0022691904,
-0.00020934447,0.00029792458,0.0025030937,-0.0021987627,-0.0037869971,-0.0014987443,-4.093188e-05,0.00059600799,-0.00048925878,0.00097819914,-0.00088060595,0.0027646252,-0.0072302848,0.0013408032,
-0.00099427133,-0.00095156864,-0.0018153658,0.00083829565,-0.002680626,9.2330383e-05,0.00041340023,-0.00043012434,-0.00078009265,0.0013154433,-0.0011960863,-0.0013748076,8.5281002e-05,-0.0017069312,
-0.00067285773,0.001906463,-0.0004104872,0.0015325358,0.0013600331,0.0020823064,0.0012521795,-0.0033212147,-0.00085785513,-0.0031587736,-0.00096971696,-0.0069500012,0.0027727076,0.00077876884,
-0.0010943069,0.0020879701,0.0032436331,0.0029198393,0.0044120149,0.00061136754,-0.0019185096,-0.0031685828,0.00014900032,-0.00086558744,0.0016597514,0.00087412502,0.004152144,0.0050304322,
0.00012263864,-0.0012186119,0.00018059112,0.00013657191,-0.0010273715,-0.0034201061,0.00044528995,-0.0011474967,0.00061519326,-0.0018521503,0.0017512011,-0.0008120816,-0.0017145896,0.0012600919,
0.0036174729,0.0040259414,-0.0012352413,0.0068713172,0.004732916,-0.0022164898,0.0027440809,-0.0030016204,-0.0016852241,0.00079661763,-0.0042512642,-0.00049987744,-0.0046275491,-0.0052065118,
-0.0006860321,-0.0011864779,-0.00046173524,0.0020748252,-0.0023349449,0.0029253814,-0.0012080611,0.0022019994,-0.00074000026,0.00058187633,-0.0016901166,0.00072088222,-0.0029482011,-0.0013755038,
0.00085372103,0.0022797252,0.0034396391,-0.0013653966,-0.0033412567,0.0023932681,-0.0048913073,0.00044611338,-0.00013657681,0.00062625038,7.3209128e-05,0.0031127777,-0.0028866155,0.0011400588,
-0.0018806514,0.00084463573,0.0051954218,-0.0061636119,-0.0014074506,-0.0024085331,0.00028630926,0.00089086464,-0.00069165282,0.001002704,0.0011008815,0.0024248059,-0.0013369922,0.0021822477,
7.2255111e-05,0.0011565694,-0.0014086333,0.0034949056,0.00067718018,0.0010260347,-0.00094433616,0.00082763725,0.0012776189,0.00012759261,-0.0013424451,0.00090293801,0.0019517699,0.0015459917,
0.001648679,0.0014171161,-0.00010860226,-0.0008722841,-0.0017487481,-0.00027564689,0.00039488967,0.00059036949,0.0017089775,-0.0007337224,-0.00041135827,-0.00016186891,-0.00042818186,0.00063889896,
-0.0022493534,0.018572879,0.029014356,0.094441882,-0.0073246611,0.02124309,0.0010871051,-0.02043429,0.015239401,0.048511901,-0.003108772,0.01396931,0.042577638,0.007226987,
-0.011737877,-0.0057691984,0.021759518,0.039344516,0.035377901,0.0084027255,-0.026499638,-0.0046078461,0.0051931135,-0.043924613,0.020986996,0.019018135,0.1156229,0.040730195,
-0.02564141,0.019986057,0.0035346471,-0.096661375,-0.011297691,0.0099472124,-0.014151183,0.0041972763,0.0035691235,0.015875282,0.0020347236,-0.027183036,-0.074532712,0.018730471,
0.0033116537,-0.0063410547,-0.036986311,-0.0062371216,0.003660217,-0.0096809626,0.0025592034,-0.035821153,0.0033374289,-0.019994033,0.018941632,-0.0052317702,-0.0095296286,-0.030515814,
0.028560007,-0.017332867,-0.051249053,0.028627215,0.027359461,-0.0070398544,0.0017159494,0.041706817,-0.002045408,-0.022970167,-0.010951824,-0.010397138,0.022246074,-0.027455271,
-0.0099436473,0.014793737,0.010234354,-0.098017348,0.051325371,0.051336028,-0.031736986,0.038505067,0.0053631687,-0.028231352,-0.041846912,0.061449101,-0.014024936,0.066123974,
0.0033929425,-0.0092468723,-0.092507864,0.034139019,-0.040243776,0.028881056,0.0071671695,0.030663824,0.023497736,-0.023443392,-0.035952912,-0.046086032,0.047923223,-0.047666697,
-0.0096604031,-0.011858131,-0.037325731,-0.0097276485,-0.0081255347,-0.0071352394,0.00051931571,-0.0024454168,-0.0045873684,-0.020257647,0.0098786956,-0.039184887,0.0040674936,-0.020944525,
0.071448888,-0.041526515,-0.121518,0.045704963,-0.06052872,-0.017780584,-0.012762334,0.066915548,0.016441466,0.0041134444,-0.00027956798,-0.062372361,0.08695979,-0.082565927,
0.00078639411,-0.044761712,-0.033454425,-0.012433731,-0.021498044,-0.025744839,0.01135951,0.060270845,0.010354985,-0.029568638,0.0019188102,-0.0087264291,-0.082381096,-0.024418845,
-0.0052968524,-0.02294666,-0.088797261,0.024547503,-0.039631008,0.00017927429,-0.017855124,0.022846125,-0.0045261129,-0.0079317151,-0.020194371,-0.052257847,0.092383395,-0.059797129,
-0.019273337,-0.023193277,-0.023204079,0.046913037,-0.035649946,0.0095603691,-0.002485906,0.0093999062,-0.0095708242,-0.0093644169,-0.012305237,-0.06869006,0.089608409,-0.022873533,
0.012385922,-0.013106346,0.019961147,0.046572637,0.016119176,0.017195669,0.0027252582,0.021717275,-0.0058299085,0.021339995,-0.0069481385,-0.028815605,0.025523675,0.029626749,
-0.024685531,0.03673012,0.027636506,0.013315179,-0.0096390771,0.0062577686,0.015863494,-0.043333897,0.00109173,-0.0011828245,0.0018531278,0.026723736,-0.05283076,-0.030852254,
-0.006956091,0.027028169,-0.018276476,-0.064038734,0.090619377,0.010023395,-0.0032463735,-0.028402453,-0.021792164,0.054079877,-0.0076487887,-0.070614727,-0.074650567,0.0056501147,
-0.094580745,0.14008343,0.21432225,-0.42501119,-0.18712399,0.040480845,-0.078022829,-0.11988138,-0.10859441,0.53020626,-0.16326118,0.24503258,-0.19417521,-0.079323109,
0.0008480656,-0.00046459405,0.0078372784,-0.0015325373,-0.010306339,0.008599107,-0.0013475143,-0.0046312435,-0.00063544949,0.013081554,0.0018237983,-0.0059774611,0.001958554,0.0004127899,
0.26002241,0.059655063,0.52033963,0.25451444,-0.055523506,-0.1239332,0.13822177,-0.25522561,0.16643141,-0.099081967,0.12731651,0.71782781,0.5588149,-0.018329573,
0.0019604558,-0.013719133,0.011574068,-0.013233787,0.0022360584,-0.00508822,0.0012903802,0.012910425,-0.0036539908,0.002246407,0.0030468176,0.0059545926,-0.0049128184,-0.0037727839,
-0.0030365846,-0.0055433289,-0.013836348,0.015362289,-0.013721763,-0.0026156779,0.0050031068,0.0067253904,-0.0046515001,0.0019519355,-0.014157348,-0.011720254,-0.0021066002,-0.0076999395,
0.0026867575,0.00044983792,0.00016319847,0.0026262928,0.0029461933,-0.00084676108,0.0033016171,0.00041211174,0.0015082905,-5.4420677e-05,-0.0025873124,-0.0074916083,-0.003754037,-0.0028688916,
0.22073661,-0.079965571,-0.10182253,0.29698001,-0.067804039,-0.053858962,0.077890661,0.25440215,-0.094592424,0.18356664,-0.13416952,-0.14583243,0.020217651,-0.15907712,
-0.0030503995,-0.12440451,0.00011156705,-0.053379118,0.064584785,-0.038618424,-0.0013424492,-0.31588754,0.0088337688,-0.035254716,0.054254395,-0.0053859831,-0.079971305,-0.21332217,
-0.19102597,-0.071325517,-0.24450322,-0.13657765,0.072054644,-0.012619192,-0.018950168,0.080106061,0.034483307,0.032074515,0.28210908,-0.27192921,-0.45596735,0.32297697,
-0.027382122,0.032640886,-0.026808504,-0.022102661,0.023018388,0.0069604533,0.012720821,-0.050566259,-0.0094836321,0.013750102,-0.022863657,-0.057681208,-0.048975174,0.0031874089,
0.066917883,-0.14565955,-0.090120531,0.0085581916,-0.04052419,-0.031598501,-0.033999346,0.080692835,-0.028276474,0.038895364,-0.011522288,-0.13416606,0.037572576,-0.026537746,
0.072512308,-0.051683823,0.022126006,-0.016350273,-0.076024206,0.0072128151,0.0066337729,0.080049461,-0.0053274824,0.044727264,-0.011619443,0.038990189,0.019331659,-0.015425637,
-0.046843352,1.4170614e-06,0.017203557,0.0011059136,-0.016862809,-0.0047180201,-0.0054232088,-0.012217495,-0.0063433853,-0.037363504,0.030656503,-0.056819078,-0.014541637,0.0057666202,
0.03683154,-0.057931124,0.03885252,-0.0014523998,-0.060799209,0.014834768,0.0046823268,0.040009808,-0.0063163326,0.056755134,0.0035725921,0.036574287,-0.022606783,-0.020832812,
0.007646011,0.0066629111,-0.0081080034,0.042754826,0.016126048,0.0099719148,-0.0016336337,0.028490026,0.005202663,0.002779553,0.00090298256,-0.0063045201,-0.00044803787,0.031120478,
-8.2345538e-05,-0.0034492854,-0.068700371,0.030162118,-0.028055086,0.0086076609,-0.0070171032,0.016166309,-0.017423893,-0.006849551,-0.029704918,-0.0045478641,0.026618984,-0.021953948,
-0.0058070104,0.023479373,-0.0036419323,0.034050537,0.029682897,-0.002413129,0.0020179453,0.021997537,-0.0040700334,-0.0089440267,-0.0050682863,-0.0067104963,0.032383937,-0.032263028,
-0.042173862,-0.011370055,0.04969225,-0.17028161,0.012079244,-0.013621084,-0.012880144,-0.094308435,-0.0049611794,-0.052085615,0.040676443,-0.0029217136,-0.20590231,-0.0012622571,
0.011695399,-0.0009694019,0.0099007035,0.017783012,-0.014489853,-0.014385011,-0.0017481141,0.0035829332,0.011927124,0.016960348,-0.016234456,0.0041523268,0.0089074212,0.0097140784,
0.032186908,-0.079926963,0.021153241,-0.06475402,-0.0032838251,0.034685294,-0.016847805,-0.013338134,0.024062705,0.0076610516,0.098839043,-0.047877984,0.097484777,0.072467132,
-0.027277043,-0.01100878,-0.046801456,-0.037537205,-0.055335023,0.03078273,-0.020807948,-0.0006215779,0.0047724448,-0.030488101,0.0074757485,-0.026978651,0.013478438,0.046400369,
0.014615361,0.005021494,0.036167935,0.11219368,0.011630336,-0.0113991,0.0099958638,0.031763574,-0.0040792636,0.0064567713,-0.019703742,-0.019918401,0.054134813,0.0034762304,
0.0039779996,-0.023393447,-0.043047877,-0.061842957,-0.02472372,0.022994777,0.012209315,-0.0055204373,-0.0086818367,-0.020975376,0.023170941,-0.011019589,0.0084682136,0.020703401,
-0.0013513197,0.0014554078,0.0018327879,0.00010826886,0.0019672247,-0.00032058066,-0.00046723658,0.00093187174,-0.0010592596,0.0027578358,-0.00018004457,0.0029878684,-0.0011706351,0.00024922443,
-2.3422998e-05,-0.00056729566,0.0044028435,0.00081608001,-0.0012418834,0.00053880393,0.0020049285,-0.00070850569,0.002479663,0.0004569727,-0.0020840144,-0.00074307165,0.0061913516,-0.0013888297,
0.00025350938,0.0011807515,-0.00045664127,0.00017593043,0.0022782191,-7.7534435e-05,0.00057875453,-0.0013460904,2.0667593e-05,-0.0025847053,-0.0026814261,-0.0011485611,0.00123859,-0.0013985635,
-0.0013282478,0.0011896801,0.001300694,0.00081416261,0.0059028212,0.0013335277,-0.00037666423,-0.0011548552,0.0003132744,-0.00088030712,0.00036225484,0.0030588011,-0.00030890124,0.0022342788,
0.00073518365,0.00017007619,-0.0016945037,0.0018536348,0.00061958558,-0.0003440874,0.0011425825,0.00069347481,0.00090184515,-0.00028699575,-0.00046699017,-0.0004966405,0.0020364736,-0.00092927889,
0.002303575,-0.0014862825,0.0041775501,-0.0010717977,-0.001585735,-0.00093359852,-0.00039874997,0.0032954045,0.00086639953,0.0016451927,0.0016442432,0.0052635449,-0.00093898026,-0.00092126628,
-0.00040969547,0.00071044408,-0.0035749182,5.2481773e-05,-0.0024107229,0.00026383335,7.3596918e-05,0.00082842727,-0.00063873148,-0.00015714854,-0.0020321707,-0.00070055949,0.00027456202,0.00076236479,
0.00071804929,3.021968e-05,-0.0019634843,-0.00080834048,0.0017398635,2.8136582e-05,-9.0838778e-05,-0.00062830034,-0.00086018186,-0.0010753031,-0.00048849459,-3.4097687e-05,0.0031607626,6.059229e-05,
0.00017430111,0.001881721,0.0030847269,0.0022233028,-0.0022921871,0.0024918533,0.0011911847,0.00085877236,0.00085593699,0.00050739536,-0.0005259747,0.0040768317,-0.0025315645,0.0036502992,
-0.0013645413,-0.0007027291,-0.0016393866,-3.9924965e-05,0.00030340848,-0.0011515592,0.0011492463,-0.0016176721,-0.0014415001,-0.00041032447,-0.00046052118,-0.002079195,-0.00091549121,0.0007127097,
-0.0011960756,-0.00084769178,-0.0013216762,0.00071089853,0.0031712611,-0.0018451148,1.8123694e-05,-0.00076566044,2.3241706e-05,-0.0017763381,-0.00039252964,-0.00011748539,0.0048528811,0.00055342631,
0.0031047707,0.00077963402,0.003466078,0.00077478266,0.0003574183,-0.00017428786,6.9353916e-05,0.002779791,0.0014078198,-3.3759073e-06,-0.0010567906,0.00018790198,-0.00015165781,-0.0023172761,
-0.0016931909,-0.0019024416,-0.002900473,0.0020976552,-0.00019810693,0.00032284087,0.0010847,-0.0031792554,-4.8024087e-05,0.0002508759,-0.00012003374,-0.0027860295,0.00098429007,-0.00041925875,
0.0004426343,0.00038397645,0.00037382482,-0.0013219803,-0.00066535263,0.00019210673,0.00012726152,0.001336432,0.00045005902,-0.00017442,-0.0012651596,0.001545303,-0.0020442344,-0.0012441952,
-0.031239642,0.013668388,-0.026457225,0.029299163,0.0033805036,-0.034010039,0.013664331,-0.07615284,0.0098454346,-0.036311646,0.026031327,-0.0079314002,0.0068202505,-0.010895429,
0.041398612,0.03867077,0.057616126,-0.0050993101,-0.0083352406,-0.005814671,0.025023528,0.01710072,0.0026840857,-0.0014262098,0.0021110928,0.048790329,0.0032574836,-0.019330097,
-0.002131228,-0.029445359,-0.0039073847,-0.025429976,-0.0096359125,-0.017898706,0.018613688,-0.0033898819,-0.020719977,-0.023765709,0.019620329,-0.015612409,-0.034640171,-0.012783419,
0.0038301357,-0.010723563,0.011272464,-0.017880743,-0.010318199,0.0034821688,-0.0056592091,-0.0019807712,-0.0041552486,0.01208515,0.0097512202,-0.010240384,0.0067408413,0.028027636,
0.018111648,-0.004948501,0.0079643727,-0.0035941057,-0.00069880765,-0.007890326,0.011751802,0.020626681,-0.0064021349,0.0052464929,-0.003957014,0.012486992,0.0083340793,-0.048733831,
-0.012240853,0.001692953,0.038764769,0.033184235,-0.024185469,0.0094871133,-0.017148177,-0.025781369,-0.0062999935,0.037357664,0.019915379,0.011424099,0.017975995,-0.011863022,
-0.0023881047,-0.0088643014,0.054715614,-0.030759746,-0.026651333,-0.020807898,-0.016734519,0.01147582,0.018798264,-0.0057054705,0.020530666,0.0090369603,-0.053586484,0.036414918,
-0.0023103019,0.0053636811,0.026274902,0.0030446606,-0.012047011,0.027593587,-0.0029902536,-0.0035922982,0.0084713672,0.00013631373,-0.023829964,0.0094414041,-0.01015053,-0.0015264065,
-0.001559537,-0.051021584,-0.069167835,-0.09453625,-0.049382086,-0.039935987,-0.0099594366,0.014653526,-0.02751303,0.037732552,-0.0095713123,-0.02253654,-0.049730442,0.010143144,
0.0079118935,-0.0012834786,-0.017955421,0.034285406,-0.028484351,-0.00076750248,0.0052966965,-0.00086251841,-0.01459475,0.0036076316,-0.0047540636,-0.012874575,-0.0079001703,0.00380107,
0.022960074,0.0099245117,-0.013674655,-0.020841711,0.028027511,-0.013122352,0.0075896227,0.023410834,0.015791872,0.015836491,-0.013745555,-0.020679667,-0.020155714,0.021632091,
0.0058087224,0.00082727522,0.019083505,0.034293354,-0.0026353736,-0.022331509,0.0051124087,0.0021401289,0.0016665937,-0.00021065203,0.0074755411,-0.0016958262,0.019950769,0.018372948,
0.019157289,-0.0053570813,-0.0037168257,0.0032871486,-0.020979129,0.0045640218,0.00094170178,0.020669659,0.0028134039,0.0083408004,-0.001050966,-0.025743469,0.00174684,-0.013909675,
0.048465422,-0.015602345,-0.0089773057,-0.052859258,0.045012257,-0.023068193,0.019098469,0.026700741,-0.0063493076,-0.028182492,0.0081313814,0.020482479,-0.01940829,-0.013175889,
0.091555946,0.0031775317,-0.10236365,-0.058083326,0.076833992,-0.012239672,0.0024421836,0.045810562,0.020552688,0.062696497,-0.022370246,-0.022403582,-0.0080187021,0.0043455388,
0.52549528,0.36573498,-0.30547256,-0.17662429,0.10439804,0.49725847,-0.13956446,0.40272829,-0.0072409281,-0.20211067,-0.19333452,-0.0015501419,0.251333,0.10906084,
-0.0062690149,0.0028719179,0.0018736789,0.0052500821,-0.0034056533,0.0073918612,-0.0025901177,0.0063682511,0.0019873923,0.007446695,-0.005365781,0.013653928,0.0026453047,0.013298232,
-0.21024396,-0.073325008,-0.24078972,-0.13052567,0.071547776,-0.014568657,-0.023013377,0.071020042,0.033029618,0.034042234,0.28118116,-0.26917706,-0.47280396,0.34412538,
0.020047535,-0.0029638772,-0.012138824,-0.003448806,0.0048832377,-0.0055957865,0.0026797307,0.012853564,0.000634267,-0.00070741774,0.0093466347,0.0069736283,0.014907686,-0.0074611358,
0.0053761388,0.00055746375,0.017702238,0.0034594483,-0.022775513,8.0096238e-05,-0.0028456427,-0.00012787538,0.0034309794,0.00591239,0.0050791068,0.008497256,-0.0055132565,0.010954432,
-0.010015263,0.0003062626,0.0072640049,0.0021369162,-0.0049484279,0.0017451364,0.0022039685,-0.0030270105,0.0020177042,-0.0016939169,-0.0022637037,0.0035420638,0.0012698462,-0.0050393555,
0.05533589,0.18012184,0.041540608,-0.099307274,-0.02184578,-0.13504496,0.0070452043,-0.0021306914,-0.071410529,0.08962569,-0.086080963,0.0051222427,-0.19113492,-0.0041734712,
-0.12269782,-0.03422861,0.045161906,-0.21106632,0.074425519,-0.085729582,0.0010691596,-0.23611462,-0.0059154815,-0.12206482,0.068297666,-0.10967502,-0.43576821,-0.0035973793,
-0.051307918,0.21793771,0.52153142,0.41179519,-0.16553951,0.02079616,0.024585492,0.11655334,0.14401227,-0.16741219,-0.13518056,0.14259794,0.047215829,0.042798354,
0.035304339,0.03834339,0.044431097,0.036444082,0.057002388,-0.064726967,0.013305996,-0.0093901384,-0.02487707,-0.0077169812,-0.0092337149,0.014510531,-0.072170627,-0.014448765,
0.21766091,0.05962616,0.066712008,-0.15862566,0.044488161,0.046842529,-0.0039153186,0.042941011,0.043645654,0.03576495,-0.042479596,0.059118405,-0.10649782,-0.033143589,
0.042709595,0.083259583,0.077469777,0.045629846,0.025897996,0.014635098,0.0092958253,0.00069352036,0.026128846,-0.013385654,-0.052236172,0.021738738,0.048954029,-0.013541131,
0.010851726,-0.039623504,-0.062766338,0.034001697,-0.012017826,-0.0017300113,0.0051538756,0.0040238266,-0.015490597,0.016176372,0.025664502,0.001528,0.031295778,0.018677033,
-0.0010258533,0.030372157,-0.027980738,0.0071981445,0.059624228,0.048461529,-0.01171419,-0.019847157,0.0077920188,0.013877434,-0.052194566,-0.037165355,-0.030960348,-0.043654766,
-0.057923236,-0.0057330806,-0.033441636,0.058476464,0.060830039,0.015716911,0.008237873,0.089087734,-0.017015488,0.033372524,-0.023947236,-0.056083442,0.037363948,-0.072217744,
-0.046299472,-0.024274004,-0.012447583,0.21483559,0.047032627,0.0057319787,-0.039044606,0.083587514,0.018852013,-0.06287052,-0.026213757,0.029312195,0.19114011,0.15212876,
-0.02432338,0.0064042041,0.019379159,0.030383234,0.035022787,0.025356568,0.0029524097,-0.026899531,0.00011626836,-0.019369456,0.020534085,-0.0092136999,-0.0010153257,0.014929579,
0.016633602,-0.030063839,-0.085670341,0.069968842,-0.073804196,-0.072108295,0.020497401,0.012088313,0.00173703,-0.048895601,-0.037506531,-0.031141482,0.049986309,-0.10680821,
0.060672673,-0.00073395719,0.041615737,-0.041268547,0.0032577639,-0.00020339396,-0.0050759567,-0.04408531,0.052295261,0.018802487,0.0019762745,-0.029156325,0.033787729,0.055081913,
-0.087176306,-0.059060639,-0.052416695,0.12565997,-0.03547034,-0.010049374,0.020776306,0.0023426212,-0.012943568,0.060313249,0.00085133843,0.079736611,0.081145402,0.10211048,
-0.040463193,-0.034100754,0.023508341,0.025419742,0.036337703,-0.019352911,0.0030479163,-0.047021679,0.0036235129,-0.017174412,0.0035860427,0.047479171,-0.011014583,0.021652917,
0.050962884,-0.0040149191,-0.040684708,-0.044235195,-0.012034671,-0.027524744,-0.0038251128,0.044266608,-0.015332624,-0.014278469,-7.3902683e-05,-0.088674634,-0.023972547,-0.063038478,
-0.018444154,-0.0061267949,0.0068934838,0.10267075,-0.050818719,-0.023771403,-0.026939114,-0.042021988,0.033353657,-0.018369388,0.008034632,0.11749811,0.080229764,0.11877515,
0.00082039594,0.0031328045,-0.002159748,0.00067818976,8.5400487e-05,-0.00033829155,0.0011941028,-0.0012286647,-0.00075882993,0.0028111408,0.00036775185,-0.0027480349,-0.0044924556,-0.002984225,
0.0075859277,0.0051602277,0.0015473962,-0.0019016641,0.0039897106,-0.0037951814,-1.0059466e-05,0.0027832369,-0.00035441586,-0.0029213658,-0.0040137072,0.0054845689,-0.0029314088,-0.0019448932,
-0.0030258384,-0.0012910166,0.0055872694,0.0021758551,-0.0041822138,-0.00095534781,0.00087365209,-0.0014052608,-0.00018137111,-0.00013374959,0.00078667932,0.0033589678,-0.00095735391,0.0012437164,
-0.0028799716,-0.0011149583,-0.0032221314,0.0074948089,-0.0056807674,0.0013651449,-0.0028218622,0.0003250655,-0.0016526051,-3.7764454e-05,-0.00032284196,0.00056613664,0.0089247378,-0.0029831308,
1.9238934e-05,-0.0013262803,0.0015984188,-0.00040139072,0.003432866,-0.00085559282,0.00087848312,-0.0022075067,0.00067927051,-0.00055619238,0.001209922,0.003387435,-0.0018450513,-0.0012374967,
-0.0017972553,0.0012434544,0.0013434694,-0.0090548555,0.0048339253,0.0012681005,-0.0014829892,0.0015485533,-0.00052859669,0.00440832,0.0014891371,-0.0015028272,-0.0067382267,-0.0070291892,
0.0035752237,0.0015568043,0.0010804234,-0.0025492815,-0.00055981342,-0.00083869231,0.0012666784,0.00025773757,0.00025239612,0.0018601384,-0.00085192103,-0.003540345,0.00063683471,-0.0010831308,
0.0001790449,-0.0026724402,-0.0020075572,0.00066704307,-0.0036899754,-0.0012207285,0.0015583702,-0.00091288607,-0.00022772752,0.00066709894,0.00023074457,-0.002109905,-0.0057693776,-0.0022313427,
-0.0028563718,0.00030500096,0.00022412454,0.0012570096,-0.0017655889,-0.00021396498,0.00081210904,-3.5257081e-05,-9.3345962e-05,-0.0018180722,-0.00011238773,-0.0044460878,-0.0010205689,-0.0012778096,
0.0023626924,0.0009612257,0.00031494424,-0.0015940136,-0.0033039253,-0.001145074,-0.0016068594,-0.00012704526,-0.0010247573,0.0012265305,-0.00058296191,0.00065387819,-0.0043897278,0.0010539599,
0.0013798686,0.0016052684,0.00016532993,-0.0028746244,0.0028689096,0.0002774418,0.001705495,-0.00039735333,0.0019729995,0.002125922,0.00015642347,-0.00045108441,-0.0040863627,-0.0010819016,
-0.0026107743,-0.0013698022,0.0044341423,-0.0012563816,0.0022836496,-0.00033216131,-0.002508913,-0.00075748408,-0.00067644783,-0.0015355982,0.0019141992,0.0022650955,0.0021194848,-0.0026232958,
0.0012436147,0.0014449802,0.0010226654,0.0051123796,-0.0021104629,-8.2877451e-05,0.00077242598,-0.0027560993,0.0022242897,-0.0028877133,0.0019425085,0.0008728912,0.004835886,-0.00060940173,
0.0015311159,-0.00044198257,0.00084909749,0.00052225636,0.00079804417,-0.0019349553,-0.003153673,0.0015185498,-0.00063503481,-0.00040691825,-0.0011594676,0.0039001302,0.0007416384,0.0043551028,
-0.1120408,-0.025568135,0.089150812,0.061847166,0.063843687,0.014606844,-0.025593576,-0.037776257,-0.0018503408,-0.042633492,0.023957168,0.08880851,0.016258535,0.053623355,
0.034578006,-0.011808806,0.088965116,-0.058937904,-0.0054378571,-0.039201138,-0.014784785,-0.033443711,0.018137534,-0.018791957,0.0040503716,0.077656277,-0.044275777,-0.029048116,
0.066884592,-0.023731461,-0.080728984,-0.085093038,-0.0078931237,-0.029307556,0.02016386,0.029966477,-0.0020361314,0.056332416,0.0045407036,-0.023762569,-0.04812873,-0.035114372,
-0.014194564,-0.025853141,-0.044418821,-0.019207081,0.014686971,-0.032904692,0.015509986,0.00078659765,-0.0089157609,0.018200574,0.0023820051,-0.011467828,-0.045850431,0.023471804,
-0.0074893188,-0.011753387,-0.0064753515,0.054041566,-0.073416871,-0.031292208,0.0070225277,0.027119234,0.0058509451,-0.0053303276,0.014066493,-0.017736124,-0.0087494264,0.042116349,
-0.016607959,0.036884878,-0.021577563,-0.013163014,-0.014674997,-0.059133915,-0.0026796553,0.013651006,-0.017192067,-0.02494133,-0.012958507,-0.022552488,-0.030111575,0.01544712,
0.018655846,0.039910277,0.023078813,0.15585058,0.016030671,0.0462105,-0.016651354,0.013042046,0.023846043,-0.012745396,-0.0539588,0.095910095,0.2317503,0.0028923382,
0.029885663,0.010650304,-0.034836974,-0.055796439,-0.019300402,-0.027305513,0.0053993418,0.017621764,-0.0025005936,0.031223144,-0.024140185,-0.0200728,-0.061743088,0.012321763,
0.073999294,-0.058137152,-0.052298313,0.072185739,-0.11735417,-0.023101024,0.0062071938,0.050714339,-0.028259874,-0.0031863884,-0.017383351,0.090868974,0.050992462,-0.15842412,
0.040997625,-0.0074990051,0.047137401,-0.0065660885,-0.0064713035,-0.0066855765,-0.0015188769,0.040862555,-0.023916786,-0.04610637,-0.030385479,0.010354496,-0.061574172,-0.00037795675,
-0.044445464,0.038059689,0.051434582,0.028766985,-0.035239831,-0.054538581,0.023336148,-0.0020737976,-0.0039677031,0.044549452,-0.03476946,0.12081865,0.030088077,0.011355237,
0.0062367227,0.01443651,-0.078770643,0.0082504501,0.017780229,0.030162733,-0.027427827,0.045590067,-0.0069570287,-0.015639527,-0.040732119,-0.099345871,-0.027161999,0.057841738,
-0.011898986,0.0021270643,-0.024000797,-0.00090608977,0.035686686,0.030121361,-0.0079294019,-0.0046330082,-0.0030638165,-0.0079274238,-0.013835806,-0.042122562,0.017628566,0.00010983574,
-0.0011976642,0.017460634,0.047709716,0.043480428,0.058715047,0.015466566,0.011625479,-0.0023525215,0.0001484312,-0.0016127411,-0.017939698,0.034831694,0.098511854,-0.031920079,
0.21886164,0.093428734,-0.12200752,-0.0898228,0.046942787,-0.073908848,0.12482873,0.041925161,0.019510665,-0.011843575,-0.057662965,-0.074644404,-0.096346106,-0.062053036,
0.026495427,-0.015760232,-0.011455982,-0.07800306,-0.031537631,0.037824249,0.015572877,-0.069077327,0.039008906,-0.025371091,-0.0090152668,-0.05592403,0.071669511,-0.074086299,
-0.00016912038,0.00016073801,-0.00010468708,0.0011587176,0.0002309172,-0.00025836369,-0.00015731172,0.00050366899,-0.00043303079,0.00046779224,6.6608489e-05,0.00030700513,-0.00035085795,0.00098378576,
-0.11521726,0.20351529,0.53831726,0.45070766,-0.17162022,0.030156899,-0.0036892606,0.12335195,0.13404471,-0.17131367,-0.1331141,0.13709806,0.055700794,0.067975496,
-0.00066026758,-0.0042182799,-0.0032328279,-0.0065804157,-0.0013775175,-0.0021728168,-0.0013813683,0.0041388262,0.00049637528,0.001940194,0.0028298537,-0.0024411851,0.0054980532,0.00092876994,
0.0010497937,-0.0011050935,-0.0034611436,-0.00013201475,-0.0012815246,-0.00282889,0.00091294641,0.00013449692,0.0013581849,-0.00026164405,-0.00015739818,0.0053685897,0.011100552,-0.010486336,
-0.0022527933,0.0042499973,-0.0010287625,0.0015551678,-0.0010999146,0.00028094245,0.0029606557,-0.0033804414,-0.0036499701,-0.0016313387,-0.0049440037,-0.00054920168,-0.0011515375,0.00026561667,
-0.0258765,-0.10594002,0.069362331,-0.35381674,0.18481498,-0.025915347,-0.10419032,0.066910347,-0.056181999,-0.038425893,0.10109079,0.25877471,-0.089153516,0.31171135,
0.01623946,0.01532697,0.022310869,0.063180877,-0.006060974,0.042970726,0.067100223,0.068850184,-0.047016412,0.019898799,-0.033212755,-0.074680617,-0.12424871,0.0084880832,
-0.12965418,0.075450097,0.54222923,-0.2749236,0.21287891,-0.1179634,-0.14262941,-0.10058067,0.12400432,-0.015347728,0.086493329,0.24262187,-0.38761848,0.25999212,
-0.025708773,-0.060129052,-0.0078235745,-0.049761213,0.024658657,0.014018987,-0.015177702,-0.014242934,0.028551115,-0.014396016,0.050515676,0.16556851,0.084816705,0.10225226,
-0.042170982,-0.047204758,0.025076063,-0.027400339,0.00078756911,-0.029265028,-0.01405425,-0.02596162,0.044467574,0.032892201,0.038594563,0.088590216,0.087601917,0.070963821,
0.021153105,-0.014043341,0.022049679,-0.078350721,0.025814228,0.011736327,0.0053709498,0.024283546,-0.00061174492,-0.0034477452,-0.0032479148,0.049766733,-0.071139302,0.057996598,
-0.043287498,-0.017637224,-0.007346154,0.039105509,-0.067836695,0.013311406,-0.0079464811,-0.048646095,0.018004716,0.038912992,0.0098787749,-0.00058156519,0.023075403,-0.015453815,
0.034011334,0.03474012,-0.036521295,0.084081319,0.02157725,-4.6483767e-05,0.042071909,0.028001466,-0.0048567762,-0.0030797461,-0.0043339376,-0.045823423,-0.0019641123,0.032091063,
0.0058990309,-0.015791948,0.012990393,0.00224515,0.0031903398,0.0021467266,0.016095076,-0.0055771339,0.028830587,-0.010984715,0.0049857307,0.040178827,0.0043595566,0.044201995,
-0.017768953,-0.031302072,-0.013352232,0.074920657,0.01770552,-0.039662548,-0.011091453,0.035438525,-0.029031903,-0.01821864,-0.029964706,0.053535039,0.06836097,-0.014943774,
0.034980291,-0.007064205,-0.054377711,-0.02426501,0.0024755036,0.01245853,-0.00034952012,0.016535979,0.0019085817,-0.012212646,-0.012480613,-0.00045440145,0.040481344,-0.014930596,
0.016723863,0.030105998,0.048137964,0.05619421,0.0038029579,0.010385265,0.0032462887,0.035501559,0.011128551,-0.039672081,0.039007925,0.045847792,-0.0016151021,-0.0076944409,
0.023119342,0.04204508,-0.0025135361,-0.024264238,-0.14472361,0.0054215025,-0.047953366,0.048678031,-0.053772998,0.052887207,0.017718369,-0.087791669,0.057899196,-0.13355377,
0.017296067,-0.029453487,-0.010586093,0.075160086,-0.031234998,-0.035657479,-0.0013447634,-0.072716398,0.022805409,0.039326983,0.032178855,-0.016162453,0.080634511,0.034623908,
-0.0078169878,0.013989834,-0.032986866,0.12884162,-0.0096172219,-0.0088482319,0.0041946522,0.01455889,-0.0088136627,0.0032791851,-0.0073918043,-0.014423959,0.01678645,-0.032206385,
-0.0046107812,-0.024582619,-0.030335412,-0.020742834,0.019776804,-0.030686836,-0.006480521,0.024319319,-0.016169189,0.038131039,0.0023802812,0.018008013,-0.0065441894,0.00085771322,
-0.013151422,-0.021109982,0.014987685,0.040012223,-0.020479322,0.038193277,-0.01980498,-0.015109567,-0.02679387,0.037921432,0.00069203442,-0.0041000115,-0.026619375,0.028738237,
0.0063507724,0.0025440516,-0.0051073498,-0.003386131,-0.00018774179,0.0040670519,0.00021773767,0.0023489594,0.00074730107,0.0032245395,0.00043604764,-0.0025334306,0.00044233478,0.00059087577,
-0.001262733,0.00266171,-0.0035587105,0.0009458335,0.0012955854,2.3282374e-05,-0.0019759358,-0.0011443872,0.0020548349,0.00079679078,-0.003548741,-0.0028250929,-0.0012974233,0.0015479678,
0.0025998308,0.0030855485,-0.0037729268,-0.0065477467,0.0024143728,0.001096211,0.0011042816,-0.00062909066,-0.0020636864,-0.0012399607,-0.0017327246,-0.0039469578,-0.0015560411,-0.003012992,
0.00043776456,0.00016656965,0.00040461428,0.0019408191,0.00087531834,-0.0013452521,-0.000735882,-0.0012275943,0.00098414395,-0.00037824432,0.00040529953,-0.0010745254,-0.0020978875,-4.3284553e-05,
-0.0012897894,-0.0018728432,0.0015728366,-0.0024611916,0.00049144458,0.00071813767,-0.00011970482,0.0012863704,-0.0007368131,-0.0017023362,-3.7672962e-05,0.00093415736,-0.0020537316,0.0027865493,
-0.001754675,0.00086154252,0.00030616667,-0.0012949837,0.0022567224,0.0027636345,-0.0011038711,0.0011595426,0.00097700022,-0.0011430494,-0.00035764121,-0.0011763382,0.0010262704,0.0026103496,
-0.00044467385,-0.0044570564,-0.001912054,0.005978661,0.0026869619,-0.00058052161,0.0017512246,-0.00088738486,0.0017288954,-0.003145695,0.0024120693,0.0012423604,0.0036329928,0.00051157111,
0.0017921841,0.0015249319,-0.001297297,0.0014019653,7.9080086e-05,0.0023917119,-0.00032375614,-0.00052745643,-0.00041277641,0.001015085,-0.0024961703,0.001675416,-0.00052930357,-0.0014062857,
-0.0011469691,-0.00077902122,0.0003657147,-0.0049992018,-0.00035189693,0.0014084814,-0.0016150341,-0.00069371644,-0.0011185866,0.0021107643,-0.0017888751,-0.0012555348,-0.0055754738,0.00062442161,
-0.00028011559,-3.7086177e-05,0.0012095719,0.00018361176,0.0023232605,0.00067661056,-0.0010273834,6.4871244e-05,0.00029055276,-0.0015811322,0.0020713469,0.0089968913,0.013049493,-0.0040545905,
0.00099919963,0.0012582278,0.0012616798,-0.0028430951,0.0015350258,0.0019739049,-0.0012195155,-0.00083544154,-0.0032460872,0.0012753371,0.00021275413,0.0025457104,0.00082584601,-0.0015104602,
0.0015540802,-0.00067195946,-0.0019498398,-0.0011255756,-0.00010170366,0.001086662,-0.0024001178,4.8564082e-05,0.0016188193,-0.0044131989,0.0023983105,0.0021970478,0.0016581037,0.0027705443,
0.0012114427,0.00061732934,-8.5471905e-05,-0.0032962459,0.0011107588,0.0015103888,0.0014129225,0.0016503341,-0.0011243879,0.00047723651,-0.00065927119,-0.00036067715,0.0015494119,-0.0021465982,
-0.0010695777,-0.0024128844,0.00034302891,0.00058248992,-0.00038963234,-0.0010115827,0.00031889827,-0.00020686086,0.00070751699,0.0014924915,0.0014831229,-0.00021964364,0.0023924715,0.0012444619,
0.036138421,-0.010468577,0.0084326414,-0.080225226,-0.042543312,0.010670147,0.04403492,-0.078145383,0.030181466,-0.035457691,0.014273278,-0.027679714,-0.12892029,-0.018112671,
-0.047012044,-0.045058478,-0.01287638,-0.050402251,-0.0067364811,0.0026497782,0.0011131693,-0.0036706378,-0.0047412184,-0.0058200729,0.016054052,0.02163271,-0.077111649,0.011295653,
-0.019895827,0.037674596,0.05501242,-0.015912427,-0.053502278,0.013040674,-0.0044900315,0.0063350906,0.0022306044,0.031035666,-0.0037598046,0.0075320974,-0.010070038,0.022311195,
-0.0051588751,0.002789619,0.017082331,-0.049807879,-0.0031161284,0.0112594,-0.0044803076,-0.042968586,-0.010444248,0.025155387,-0.02704407,0.030520664,-0.037295723,0.017059336,
-0.046549746,0.024222438,0.075768524,0.021930747,0.0058056283,0.0053447414,-0.022704251,0.032324987,-0.013542436,-0.0012378293,-5.7676931e-05,0.014865792,-0.023793037,-0.041859915,
-0.029536277,0.041473624,-0.027628447,-0.031329063,-0.017031674,-0.0091822493,0.0047126422,-0.012988714,0.002641034,0.015317983,-0.029106494,-0.040689041,-0.011509584,-0.052246549,
0.03083491,-0.024613071,-0.037692382,-0.011657511,-0.045579912,0.0052420791,0.016070678,0.03874463,-0.017444777,0.080371713,-0.0025768798,-0.023203294,-0.049710367,0.034073124,
0.0059903818,-0.008283079,0.03939299,0.05411967,-0.021002043,-0.0037713833,0.00093346458,-0.005500429,0.0077891746,0.022106089,0.021460263,-0.03662632,-0.0095497982,-0.0011383424,
-0.046689272,-0.050311289,0.017938586,-0.058230218,-0.0062653462,0.01892917,-0.012159337,0.088948042,0.00206503,-0.11039885,0.074226071,0.0098429957,0.042992334,0.041224967,
-0.040433482,-0.013072597,0.058018996,0.17475474,0.041336681,-0.003164351,-0.013332878,0.054984847,-0.036030769,0.026893783,-0.035236349,0.0017912367,0.066275645,-0.064404312,
0.040597949,-0.053331877,-0.0072411747,0.031073074,-0.006991008,-0.0013870466,0.01006476,0.012713774,-0.0034714849,0.047465219,0.067027627,-0.010344663,-0.021941276,0.026666769,
-0.047710005,0.02431412,-0.0050447529,-0.004065236,-0.012732349,0.0039136178,-0.0013617725,0.010358906,0.011424478,0.0084553662,-0.016981344,0.009752412,-0.049919291,0.025222583,
-0.051443099,-0.0092163612,0.0094927021,0.06509646,0.0064291542,-0.0078210037,-0.0061144592,0.0090895739,0.012228714,-0.014836313,0.01364486,-0.02042454,0.025024356,0.040253926,
-0.021290269,-0.032349523,0.038642752,0.021473916,-0.025168917,-0.0033665947,0.002852773,-0.0071604131,0.0054376327,-0.0060388821,0.029836619,0.051886329,0.016969844,0.078326061,
-0.0020319558,0.00073606178,0.0015416441,0.0031602669,0.0016804694,-0.0024038099,-0.0010245615,0.0043842902,-0.0019761555,0.00061967204,0.00058310754,0.004006376,-0.0051197549,0.0034780969,
-0.55923623,0.13678858,0.32339616,-0.0224873,-0.22917519,0.37601243,-0.29576531,-0.36991969,-0.14355191,0.18566566,0.24590023,-0.41684627,-0.50580305,0.88461061,
-0.0060872868,0.0067228356,-0.0028363946,-0.004499282,-0.018579235,0.0053971649,-0.0067775534,-0.00060582181,-0.00066062439,0.00028898371,-0.00053980687,-0.027785257,0.001293086,0.034821087,
-0.13033841,0.081579365,0.52910295,-0.2709832,0.21257615,-0.11981622,-0.13541271,-0.10790298,0.12578892,-0.010517942,0.07748295,0.23892659,-0.38974394,0.24996661,
0.001158902,-0.0015406012,0.012869195,0.00090235618,-0.0026046525,0.0037021134,-0.00031408357,-0.0087873618,-0.0013734726,-0.0048721834,0.0078002033,0.0088702977,0.0022767589,0.00042367505,
0.010708827,0.0031490358,-0.00070100277,0.021218777,-0.0060828639,-0.0089507425,0.0075852249,0.0016958343,0.0016230349,0.003967085,0.00085285924,0.010196414,-0.0049093983,0.0088124621,
0.00062063848,0.00069295997,-0.00029374405,0.0042413213,-0.00034001187,-0.00040766337,-0.0024758345,0.0072199568,0.0024724911,-0.0013988452,0.0018307404,0.0012179031,0.0032546184,0.0016868158,
-0.012431588,0.082969605,0.051715493,-0.0018362406,-0.039115413,0.026990543,-0.002609494,-0.029918673,0.021138946,-0.062167819,0.014794105,0.080270012,-0.071337078,0.088249249,
-0.23745998,0.011968279,0.079880522,-0.18364773,0.00993325,0.0051601621,-0.072418294,-0.23016522,0.043009168,0.004102348,0.032938755,0.11387786,-0.12059196,0.062406362,
-0.40509156,-0.63443713,-0.32304935,-0.071762592,-0.21014987,0.26717318,-0.37813862,-0.012674907,-0.075079153,-0.26595601,0.31219698,-0.60198695,0.58609842,0.20268528,
0.045493224,-0.0091968721,0.047731185,-0.15939591,-0.015617545,-0.0064187854,0.023631229,-0.018882914,0.006270432,0.0084958771,0.032577861,-0.031340406,-0.0618921,-0.046965508,
0.064475919,0.19419163,-0.1397389,-0.16017494,-0.031546694,0.081873911,-0.013212269,0.085261441,0.0077397766,-0.00041417913,-0.023912583,-0.027447943,0.1089195,-0.031554146,
-0.0072465093,0.045185373,0.030022192,-0.064133011,0.049546309,-0.021449565,0.02041476,-0.025839031,0.0037168715,-0.0058617717,-0.014698305,0.062281898,-0.032867859,-0.0031410175,
0.01359101,0.052769347,-0.0066235182,0.15415546,-0.031641631,0.00052870948,-0.018454501,0.027794873,-0.043914531,-0.0098588616,-0.0053926508,0.013777638,0.029136331,0.005430224,
0.0060200542,0.024604439,0.043500079,-0.057488353,0.11323413,0.012226964,0.0090731296,-0.0021241093,-0.0011201846,-0.029986946,-0.0374769,0.0094243036,0.029562251,-0.020275244,
0.012923719,0.0081524232,0.065625095,-0.037395052,0.083204326,0.046565417,-0.002976617,-0.027523303,0.025386064,-0.048116312,0.0029633539,-0.030277834,0.11484891,-0.073750939,
-0.0060903483,0.05782432,0.017347498,0.043949028,-0.044299533,-0.014742716,-0.0010907434,-0.016419253,0.023495828,0.011974883,-0.011680097,0.059901979,0.033580143,0.018010129,
0.028073513,-0.0025488865,-0.027554098,0.0033297659,-0.023191078,0.0066295594,0.0030080012,0.0040379636,0.0060535893,0.037515825,0.0088917652,-0.040378711,-0.0067995412,-0.00018945839,
-0.0059007035,-0.016658049,0.016015996,0.12651123,0.10997751,-0.048139084,-0.010707989,-0.017832246,-0.00036177494,-0.10708092,0.027926558,0.073536563,0.15526268,-0.056831572,
0.027110628,-0.019521886,-0.0056191771,-0.043720375,0.014793903,0.018648201,0.042118528,0.058906469,-0.027778817,0.019163245,-0.0072991951,-0.012467204,-0.096593814,-0.027236229,
0.0037815684,0.040954267,0.01651888,0.074922005,0.013562529,0.00071419588,0.049807164,-0.020454614,-0.043689868,0.0057629664,0.094281415,-0.17331257,-0.014536991,-0.034239922,
0.015651818,-0.0023979915,0.06208482,-0.05629154,0.042266554,0.0048793172,0.00021168881,-0.014884229,-0.022352167,-0.017431313,0.048350459,0.0069287334,-0.023394061,0.018289581,
0.0024449976,0.043226118,0.039410164,0.090649406,0.014699871,0.0048148628,0.023726376,0.0033861772,-0.015358218,-0.027253176,0.0077722932,-0.016791432,0.11760331,-0.062979636,
0.020561105,-0.026373059,-0.025251764,-0.1220451,-0.013338886,-0.043383692,0.01826687,-0.013678172,0.0019942678,0.050532478,0.0099296307,0.081252753,-0.025174637,0.030541423,
-0.0013506326,-0.0029721063,0.0019836563,-0.0050359751,0.0023175735,0.001186338,-0.00096532155,-0.0010402744,-0.0013554789,-0.0024211853,-0.00044222183,-0.0070054417,0.003335143,0.00031253396,
-0.0028958636,0.010870189,-0.0037000305,6.2808967e-05,0.0010502257,-0.00037040285,-0.0036842157,-0.0021104651,0.0036450845,-0.0016277858,-0.0080220753,0.010421897,0.0064908784,0.0044450743,
-6.7973982e-05,-0.0024253931,0.00032478775,0.00047828796,0.0022085365,-5.9679375e-05,0.00034478435,0.0018245881,0.00035189474,0.0018109168,0.0024540473,0.0053274881,-0.0014312635,0.0046788731,
-0.0028125931,-0.00035706064,0.0028322571,0.003032387,-0.0010754091,-0.00030484273,0.0006861125,-0.0038314482,-0.0005887448,-0.0023563777,0.0022315198,-0.0049288132,7.3222994e-05,-0.0030592772,
0.0038535181,-0.0021678958,-0.0020472251,-0.0020050773,-0.00096300106,-0.0011034885,0.00048730697,0.002167428,-0.00066102856,0.00041449813,0.0020220428,-0.0016308879,-0.0010098659,-0.000911564,
-0.0022305627,-0.00070720211,0.00059625756,-0.0041543674,0.0053080255,0.0027988504,-0.0024135818,0.0012707831,-6.4989768e-05,-0.0022591868,-0.0029489311,-0.0062029258,0.0012929791,0.0005764722,
0.0012272851,0.00096152799,-0.0060512155,0.004960033,0.0032121903,-0.0010454053,0.0013451898,0.0036909718,-0.00014556251,0.00021684427,-0.0040179099,0.0011137422,0.0016816047,0.00059651355,
-0.001856351,0.00074094083,0.0012821998,0.0001318151,0.00096049753,-0.00068627862,-0.0016687816,0.00089723454,0.00015415607,0.00032325882,0.0023178322,0.0012914503,0.0050521163,-0.00054643401,
0.0040838887,-0.0016933622,0.00087792573,-0.0024299567,0.00084308138,0.00078935176,0.0021809682,0.0011845829,-0.00040854116,0.0059691707,0.0003456901,-0.0031659831,-0.0027180826,0.0047767577,
-0.0027057314,-0.0018626751,-0.0012130335,-0.00067776221,-0.0033991482,0.0007742105,-0.00043379237,-0.0029234956,-0.0015804915,0.00096474498,0.0016114059,0.0066872047,-0.0060090272,-0.0011031448,
0.0022996335,-0.011604742,0.0071361077,0.0049533856,0.0037313357,-0.0043525099,0.0005686266,-0.0027541981,-0.0031959851,-0.0047859992,0.0096974288,-0.0043578845,-0.0043411188,4.3266223e-05,
-0.0046059736,0.0025198214,0.0042065203,0.0013121648,0.0014955386,0.0016056572,-0.0029071393,0.0028273812,0.00065597215,-0.0012266431,-0.001297477,0.0020062366,0.0020507831,0.0067039147,
0.0025274675,-0.0020401008,-0.0067429246,0.0025681707,-0.00048876299,0.0012224289,-0.0002196962,0.0022491665,0.00084236763,0.002809403,-0.00094551283,-0.0023360716,0.0042949454,-0.00034554298,
-0.0011950839,0.0015295303,0.0036584139,0.0001116289,0.0002479639,0.00075507903,-0.00017602844,0.00090563087,-0.00016546212,0.00065021275,0.00085559361,0.00067104668,-0.0025689664,0.0027577012,
0.066030259,0.034525956,-0.059662361,-0.0048859182,0.018784856,0.018398965,-0.0040361757,-0.0040888665,-0.007460208,0.0054677852,-0.03418915,0.0012158072,0.009382304,-0.048821395,
0.044393214,0.045570538,-0.014243074,0.01037252,-0.041601478,0.023242324,-0.0010905671,0.027912056,0.020874582,0.0025512537,-0.021238346,0.055236214,0.1491213,0.026871068,
0.016974252,-0.021247883,0.10113177,0.051383397,-0.011246196,-0.02622955,0.029302864,0.026334986,-0.020175334,0.026254906,0.00041469424,-0.020722164,-0.029759455,-0.020600589,
-0.0058980756,-0.010080949,0.036468254,0.0029552854,-0.00083957014,-0.015510533,-0.00092644097,-0.01923012,-0.0080967783,0.0015317565,0.024082729,-0.00048669704,-0.038436407,-0.015841297,
0.0091414184,0.0018444389,-0.01822933,-0.05493014,0.067915067,0.019886423,0.00092861694,-0.00064647835,-0.0044346897,-0.0031957974,-0.013957171,-0.010190051,-0.0069140392,0.027326098,
0.029970659,0.036455501,-0.019510377,-0.060264171,-0.016025428,0.056080168,0.021299687,0.0077045886,-0.012664297,-0.019754479,-0.042758388,-0.017806968,-0.027291236,-0.044803847,
0.050868106,-0.07015011,-0.051678101,0.011230506,-0.018140473,0.0076360012,0.052731565,0.045017453,-0.010340637,-0.029260747,-0.01216193,-0.026431443,0.00089605187,-0.023149429,
-0.016756001,0.016065494,-0.023205812,0.042254943,0.0011078016,-0.026371194,0.008054481,-0.002800363,-0.0068760432,0.010045717,-0.0013096642,-0.039227739,0.052126727,-0.022781069,
0.0085500554,-0.070983066,-0.066824293,0.061934098,0.0034356036,-0.010130157,-0.014481689,0.017896523,0.006197832,-0.03172007,0.020205945,-0.041815108,0.12937741,-0.065832173,
0.041251429,-0.014701233,-0.0075622289,0.044843916,0.054476536,-0.037199797,0.025626686,0.059016639,-0.0075923645,0.10590495,0.0076699127,-0.061311515,-0.01055853,0.043804765,
-0.031810024,0.0079802405,0.092940169,0.042975272,-0.0087658964,-0.03043586,0.016438668,-0.015914667,0.0041315487,0.029097291,0.092052683,-0.044365949,0.0084387696,-0.042994172,
0.03901739,0.048038278,-0.086410117,-0.029499098,-0.0066417156,0.016383414,0.0031190786,0.026894757,-0.0018794526,0.031860195,-0.067767174,0.030731752,0.01926111,-0.059326202,
-0.013203365,0.029252456,-0.020759193,-0.0098828784,0.0032223589,-0.010891418,-0.0084467329,-0.011824347,-0.0071831071,-0.0064880031,-0.01372421,0.015376992,0.035827163,-0.0059432278,
-0.035386698,0.0036408214,-0.048075459,-0.0089629121,0.02135478,-0.013417883,0.0057682705,-0.014983619,-0.0015176606,-0.020169102,-0.0096092356,-0.03574912,-0.040342046,0.069126111,
0.10349821,-0.030947937,-0.016728762,-0.12203321,-0.0064475503,0.0079487353,0.022068927,-0.052038464,-0.020951352,-0.033933039,0.011816942,-0.0080043992,-0.11048863,-0.074530078,
-0.30978777,-0.0813666,-0.018803158,0.67155357,-0.24811712,-0.047809963,-0.10368762,0.20298581,-0.27237881,-0.063421188,-0.020275895,0.17853755,-0.11916401,0.34520309,
-0.0097652288,-0.0033891393,0.0095413701,0.011109061,-0.0007645207,-4.0116841e-05,-0.0015168699,0.0043497423,-0.0040949339,-0.0018333503,0.0016422608,0.01059448,-0.0097881624,0.0081348945,
-0.40150693,-0.62625805,-0.31479478,-0.091589808,-0.18178669,0.28887299,-0.37373073,-0.011369548,-0.074639248,-0.27303473,0.29334676,-0.61762608,0.59107795,0.1821935,
0.010094264,0.0081924921,0.022797892,0.015289746,-0.0044738222,-0.00026456619,-0.00030401924,0.021566298,0.011043777,0.0067111533,0.004448423,0.015989422,0.0081689366,0.005739635,
0.0042719712,-0.0075645952,-0.016896651,0.0042579581,0.0096384087,-0.019673631,0.00609434,-0.0047470659,-0.0044264488,-0.012164517,0.0034252816,0.0048216268,-0.0098638702,-0.0011021415,
0.0040642969,-0.0057790753,0.0091511928,0.0020940135,-0.0058141945,0.0012161601,0.0013809279,-0.0075554243,-0.0020813176,0.0052568681,-0.0014210817,0.0064389956,-0.0062335712,-0.0087721858,
-0.045714108,0.20977722,-0.071525135,-0.19405904,-0.10334033,-0.025033433,-0.032803958,-0.02862918,0.044687228,0.042451652,-0.14022657,-0.063667474,-0.026545532,0.22706354,
-0.13294139,-0.10382195,0.069738944,-0.18518039,0.11297159,-0.087024849,-0.030317985,-0.18367406,-0.02678747,-0.30834835,0.018796997,0.17937611,0.0056798591,0.0215009,
0.50931676,0.015321532,0.11522873,0.27392785,0.35552793,-0.17801635,0.15043983,0.35024508,-0.2363588,0.40898574,-0.10172276,-0.31780578,-0.58855938,-0.48377274,
0.053695266,0.063424352,-0.057449956,-0.028687902,0.076266408,-0.0033748123,-0.0055119411,-0.0073277607,0.01086958,-0.025383812,-0.008837756,-0.013511602,0.022529092,-0.06344055,
0.064236356,-0.012151676,-0.27984871,0.0041786919,0.07357036,-0.080207472,-0.0055213781,0.10831589,-0.039255493,-0.046183897,-0.057810939,-0.063503884,0.18906798,-0.079194936,
0.007686617,0.023745018,-0.00166637,0.0095717968,0.092555101,-0.020315266,0.023878872,-0.02412411,-0.0048809218,-0.0068655541,-0.011920975,-0.028605337,-0.00054259636,0.026117848,
-0.020829884,0.021837499,-0.056597832,-0.01975666,-0.026128565,-0.0031902808,0.0055803079,0.045813529,-0.03327758,0.03599834,-0.014209737,-0.018982095,-0.054668247,0.026070827,
0.02522998,0.0179122,0.056444734,-0.096088035,0.042218066,-0.0035851512,0.0038357826,-0.0021410037,0.016318621,-0.0020324849,-0.013171011,-0.0046658133,-0.01089025,-0.057576109,
0.02405884,-0.044323566,0.065866391,-0.039159589,0.04717763,0.088454165,0.014839988,-0.0082881977,-0.016248821,0.0020041087,0.010093542,-0.025325424,0.026730752,-0.12184182,
0.04026802,0.02910385,0.027631256,-0.099427636,-0.053438085,0.01039809,0.015369947,-0.058295236,-0.01501457,0.071354891,-0.018551186,0.043790153,-0.073178319,-0.022683704,
0.0057805507,-0.019685262,-0.025266929,-0.043609697,0.055200158,0.016824299,0.0022000199,0.00024989287,0.0074747925,-0.032582462,-0.012679162,0.0094552015,-0.021736811,-0.015837681,
-0.033441181,0.027511883,-0.056205407,-0.030556985,0.024207297,0.032297557,-0.024202876,-0.1060345,-0.00081549579,0.0075366493,-0.0094444179,0.0043766175,-0.010698699,0.0017428898,
-0.03451795,-0.043547948,0.020841884,-0.031642059,-0.030854303,0.010006573,-0.016144789,-0.040454543,0.04192556,-0.068466819,0.0031402065,0.063995686,0.036933008,0.077977175,
0.054789142,-0.044890214,-0.16424721,0.027182301,-0.098918454,0.058911558,0.06855208,0.029050639,-0.015029838,0.021834063,-0.11271986,-0.18346264,-0.088490272,0.012110922,
0.023423072,-0.021592029,0.017272559,0.076330799,-0.026187873,0.034675434,0.0016750792,0.00011704842,-0.015961112,0.022369702,0.044489981,0.035006354,0.023029232,0.055345736,
-0.10367345,-0.037525505,0.0037680013,0.045523791,0.076449417,0.03551794,0.00077668115,-0.037286243,-0.042861151,-0.026071008,0.012174465,-0.071875205,0.011737577,-0.024125525,
0.05937399,-0.016666166,0.0018699099,0.065822061,-0.050625463,-0.049346892,0.0074513404,-0.003933848,-0.0088891282,0.095215766,0.10148938,0.018421465,-0.050413789,0.042971831,
0.00066947505,-0.00053668778,-0.0056212397,0.00027734875,-0.0019902702,0.00030049853,-0.0010011432,0.0019810696,0.001389573,-0.00063963794,-0.00041698419,-0.0063089139,0.0014279207,0.0081536886,
0.0026954878,0.0034916198,0.0061211606,0.0020823581,-0.004337076,-0.0020960305,0.0010597199,-0.0031387863,-0.0013191116,0.0042968871,0.0042185282,-0.0014560137,0.01456664,-0.0057835756,
0.0015006467,-0.0030866676,0.0056715858,-0.00018221114,-0.0039294291,-0.0011085355,0.0025118938,-0.0017098294,-5.107294e-05,-0.00015248418,-0.00079418112,0.0082201593,-0.002647291,-0.0041673596,
0.00084421278,0.00059916711,-0.0031723234,0.0013930826,0.0047899163,0.00074822015,-0.00029504556,-0.00077369776,0.00080835844,-0.0016425654,-0.0017781989,-0.0045934624,0.0023462299,0.0012328097,
-0.0023989292,-0.0013288053,0.0018479998,0.0013915798,-0.0002584978,0.00024933856,-0.00064849278,-0.00073537293,0.0002732722,-2.0508239e-05,0.0012114429,0.0018404338,-0.0036695543,0.00054736995,
-0.0030070868,0.0013840717,-0.00068819027,0.0018211659,-0.00049842631,0.0050152069,-0.0061665304,0.00068197365,0.00066066442,0.0030959852,-0.0012972397,0.0010931293,0.012266369,0.0011817761,
-0.00074954507,-0.0012704135,0.0056550655,0.00048494073,-0.00070161968,-0.0011986621,0.00076674105,-0.0030806169,0.00074690576,-0.00064334474,0.0025876851,0.0029611784,0.00039304916,-0.0036467112,
0.0025010505,-0.00064893722,0.0007250156,0.0039072212,-0.0030607795,-0.00083106548,0.0024195493,0.0032895325,-0.00025328542,0.0020025186,-0.0017605438,0.0043537314,-3.9398631e-05,-0.0019598635,
-0.0016641309,0.00097149586,0.0084468322,-0.0015236894,0.0016982154,0.0033509671,4.414406e-06,-0.0017786838,-0.0012957141,-0.0027658315,-0.00075654632,0.0066212073,0.0025697394,-0.00048367775,
-0.0046014648,-0.002474546,-0.009657215,0.00046172573,0.0014929952,-0.0031700982,0.002311753,-0.00028141642,-0.0012706151,-0.00033856292,0.0035686213,-0.0058728441,-0.0030313498,0.0022751734,
0.0037292603,0.0092859294,0.0026145031,0.017935207,-0.0009967841,-0.0024406718,-0.00087550975,0.0017963588,0.001991305,0.00027826949,0.0036501836,0.0081465644,0.011377321,0.0018767178,
2.9435761e-05,-0.00029029159,0.010094611,0.0029425318,-0.0063098217,0.0027863528,0.00027311914,-0.0024710432,0.0025066656,0.0036339633,-0.0038675206,0.0045207413,-0.0025511043,-0.0019402633,
-0.0012981024,-0.0017657246,-0.0086153815,0.0036912949,0.0013988385,-0.001599616,0.00066593617,-0.00088894567,-5.4141582e-05,-0.0031346445,0.0023608052,-0.0015624369,0.0070885712,0.0010796182,
0.001979939,0.00077560225,0.0064151078,-0.0012394054,0.00065366453,0.00023769479,6.2694494e-05,-0.0012104192,0.0020664549,-0.00080421327,-0.0023809043,0.0042811595,-0.0001471227,0.00068170661,
0.0029247112,0.070901272,0.082230308,-0.064974439,0.034153284,0.015892151,0.0044161082,-0.040785344,-0.0094258501,-0.0084883881,-0.05328093,-0.065590804,-0.091326326,0.0079394354,
0.034807318,0.12030653,-0.052861351,0.084712737,-0.0025366276,0.026316455,-0.030057552,0.023590291,-0.02150895,0.011591021,-0.075453065,0.043933713,0.34302943,-0.019546445,
-0.035094252,-0.046539291,0.075481086,0.092765704,-0.051306088,0.024605754,0.0019007204,0.022605223,0.0072734475,0.037720432,0.041872227,-0.008890308,0.036877856,0.032720228,
-0.011930192,-0.02974508,-0.0075704087,0.03089195,-0.037847371,0.010005701,0.0023076869,0.011786166,-0.0061899383,0.034474835,0.014703468,-0.0047750201,-0.067065574,0.0083390697,
-0.013492273,-0.049633916,-0.05828757,0.024159562,-0.0089204044,-0.014810769,0.0045242338,0.016312327,-0.01852673,0.022302726,0.013626417,-0.038548643,-0.038719809,0.03990774,
0.046267242,0.057527667,0.0072251471,-0.084349548,0.027482679,0.018605912,0.0091686874,0.033538006,-0.0093894954,-0.02411214,-0.030650561,0.0093319037,-0.02797393,0.075145712,
-0.053830922,0.034264035,0.057030481,0.10034317,0.0084452591,0.046645922,0.049088699,-0.03277349,0.00018053023,-0.024539593,-0.0097708798,0.016354113,0.022419727,0.0085452168,
-0.0034446245,0.022824732,-0.025374389,0.041375973,-0.040764973,0.0059387658,-0.0071582932,-0.0085124167,0.006738479,0.021701333,0.049497328,-0.052528911,0.031489336,0.016888038,
0.059798175,0.077824889,-0.082877179,0.034071813,-0.028846373,-0.019932773,0.033931896,0.0087068616,0.0057375632,0.0090787297,-0.046458263,-0.071546096,0.028401492,-0.0012817306,
-0.063220966,-0.05880047,-0.075465007,0.11315976,0.037298306,-0.037671598,0.015182747,-0.01233254,-0.016097798,0.026090383,0.045954574,0.049937128,-0.022357837,0.059515921,
-0.017339437,-0.045226331,0.0039526923,0.22833023,-0.026366864,0.019388654,0.033302816,-0.04119789,-0.054067656,-0.035206516,0.059276645,-0.0013765701,0.073825217,0.020204155,
-0.03368083,0.027888647,-0.10433352,-0.068532209,0.052980378,-0.030959949,-0.013755868,0.030859914,-0.023731646,-0.0094441667,-0.045566632,-0.036716364,-0.053165236,0.0012908829,
0.0058422754,0.0049694993,0.014622239,-0.049931407,0.016782737,-0.019106448,-0.019669924,-0.00525328,-0.0044548156,-0.0016775865,0.024931268,-0.0075614675,0.055932597,-0.027336067,
0.0091944559,0.039058697,0.034636465,-0.057690491,0.033773808,0.043221959,0.022776581,-0.027768349,-0.0098840928,-0.0012372972,-0.0298058,-0.02283533,0.0098383473,-0.0051353068,
0.14258705,-0.012629288,-0.061174005,-0.27602741,0.018188647,0.0055870764,-0.0087317374,-0.068608094,-0.0020629701,-0.025205037,-0.00900174,-0.11191547,-0.16334443,-0.028527593,
0.18754124,-0.32706143,-0.71361251,0.37867882,0.46192217,-0.41318463,0.32564147,-0.014182994,-0.13098156,-0.18125279,0.13615826,-0.39664455,-0.058758595,0.37030849,
-0.0023176041,0.0054370197,-0.022826432,-0.0054972467,0.0025890553,-0.0072239781,0.0019857653,0.013320153,0.00025479754,0.00051447587,0.0014980683,-0.017815356,-0.011185391,0.016535002,
0.49115927,0.025829996,0.12779826,0.23313502,0.37852122,-0.1676632,0.14673674,0.35361967,-0.24314794,0.39689734,-0.10735768,-0.32443336,-0.59999203,-0.51593219,
-0.017620945,-0.010520433,0.0040147593,-0.016466589,0.016107106,-0.0036210696,-0.0035128366,0.00083715284,0.011078865,-0.0028433426,0.012124302,-0.013141393,-0.020311796,0.00089076154,
-0.0033523043,0.0070108663,0.002005058,-0.0019375788,-0.016434687,-0.0071502677,-0.0056960128,-0.001843397,-0.00043717105,0.0036028185,-0.0052501511,0.0062642487,-0.0021064951,0.011830467,
0.0014035411,-0.0007214552,-0.017921043,0.0063827656,-0.0041691349,0.00053134292,0.0039489831,-0.0063859948,-0.003304275,0.0014306952,-0.0042205998,-0.007302318,0.0083515113,-0.00347911,
0.10761366,-0.13866694,0.10482472,-0.12746015,-0.10084581,-0.11251254,0.023714894,0.087983846,0.0052476834,-0.01417509,0.085444355,0.070832137,0.033119636,0.088335064,
0.19093973,-0.072180731,0.003873706,0.27041559,-0.033929274,0.023195888,0.046983367,0.25252552,-0.098633495,0.034527437,-0.13343127,0.065766915,0.3705994,0.054555647,
0.10357141,-0.15953683,-0.82944718,-0.46580562,-0.24298846,-0.078755749,-0.023144726,0.4422043,-0.17847111,0.20866278,0.03045029,0.28008121,0.42004251,0.32001649,
0.10991396,-0.020154475,0.0090440766,-0.12423631,0.027711274,-0.062272451,0.0018586411,0.068406312,-0.050006435,-0.085250148,-0.0081506023,-0.054685828,0.031544997,-0.079085299,
-0.01203428,0.063549988,0.0093003229,0.021442666,0.13414806,-0.1098767,0.06579205,-0.074891277,0.0053654678,-0.026117075,-0.013848341,-0.069154127,-0.16382287,-0.01959575,
0.045245496,-0.017034155,0.015888681,-0.043594759,0.048500366,-0.0016840985,-0.018044538,-0.037300669,0.01006017,-0.028064938,0.00073178553,-0.037764132,-0.015350126,-0.085689454,
-0.095482636,-0.014534585,0.076535221,-0.047728667,-0.06612612,0.01265527,-0.016564113,-0.033156207,0.012066346,0.014971524,0.03299045,0.05431757,-0.062519925,0.14039908,
0.061914479,0.019705788,0.026936979,-0.02511933,0.016752043,0.047424936,4.6909751e-05,0.038523024,0.038054799,0.023982712,-0.027410809,-0.041250364,0.083041522,-0.12053277,
0.031807136,-0.024811333,0.0080069771,-0.051523682,0.071811676,-0.0036490831,0.017510796,0.021201119,-0.0029809318,-0.033146511,0.0035328948,0.00022470804,-0.010168391,-0.062794329,
-0.071273149,-0.033740871,-0.056194984,-0.035390537,-0.044067695,-0.017087245,-0.017377313,-0.081110564,-0.011682378,0.021861915,0.023601167,-0.050869108,-0.10696485,0.0031742347,
0.014653655,-0.015270185,-0.011947843,0.040035007,-0.047645212,0.0018088317,-0.0068197244,0.055490437,-0.024320021,0.025848489,-0.023694559,-0.039172909,0.030752861,-0.0059905728,
-0.070673743,-0.037469776,0.12154707,-0.01225428,-0.065441091,0.043301519,0.051605526,-0.036884599,0.10246294,0.027393957,0.034879423,0.11840764,-0.037959125,-0.010914218,
-0.010446654,0.017298076,-0.071301585,0.040686102,0.024875505,0.032376711,0.019195095,0.021699487,0.010679061,0.09022031,-0.0075356428,-0.016907173,-0.012690529,-0.03399399,
-0.053996378,-0.044508053,-0.055166897,-0.14307117,-0.034743267,0.022446316,0.018823659,-0.07021714,0.033138865,0.043391558,0.042980242,0.035803334,0.14626124,0.038235402,
-0.023106131,0.0049403728,-0.015000072,0.021664107,-0.021767263,0.022879025,0.027161766,-0.048110682,0.01302828,0.016872419,-0.015807891,0.067739735,-0.0003794405,-0.001434961,
-0.0056353609,0.0079460874,0.020299899,-0.035665984,0.13373454,-0.019449688,0.014988795,-0.029613703,0.0063852294,-0.018910069,0.028558305,-0.04554387,-0.065987117,-0.024040842,
-0.0042405102,-0.040410745,-0.057973491,0.097856645,-0.17930956,0.020167934,-0.010728778,-0.024992035,0.021211372,0.0079412291,0.0016427756,0.073413539,0.018884991,0.020950908,
0.00026895829,0.0017438361,-0.0015974867,-0.0029948253,0.0024615199,0.00022610971,-0.0006754092,-0.00046532085,0.00016391391,0.0028728754,0.0004035584,0.0024779325,-0.0034274166,0.0010815468,
-0.0022679618,-0.0053414635,-0.002478925,-0.0047550725,0.0043428019,7.8847918e-05,-0.0015928401,-0.0013431075,0.0020422138,0.001287613,0.0044817356,-0.0083365556,-0.0052825311,-0.0058989429,
0.00096592733,0.00025303812,-0.0010055239,0.0010131422,0.0017561905,-0.0024960462,-0.00058164585,0.00057486326,4.4724055e-05,-0.00051160105,-0.0012692395,-0.0035399646,0.0023198454,0.00013491201,
0.0031384142,-0.001261298,0.0050333358,0.0031422191,-0.0020343461,0.0019196862,0.0007533434,0.003966383,0.00013819619,0.0014627087,-0.0007601096,0.0027829018,0.0032525003,-0.0014819422,
-0.0014606284,0.0023515605,-0.0039455654,-0.0028020651,0.0041324379,-0.00040352325,-0.00036759492,0.00016318441,-0.00084638923,-0.001181187,-0.00086472778,0.0020391903,-0.0033987779,0.0021444819,
0.0014055882,-0.0013179635,0.0058450213,0.0021530979,0.0035133353,0.00053033444,-0.00026227637,-0.00076308426,0.0010436754,-0.0014221293,0.0036323912,0.0041679644,0.0046860497,-0.0020695635,
-0.0060432855,0.0031488725,-0.00044902731,0.00062673883,-0.0007916541,0.0021672923,-0.0013938293,-0.0012436211,-0.00068040405,-0.00096531009,-0.0031921255,-0.0015123318,0.0012691749,0.00080574414,
0.0012677128,-0.0026771157,-0.001324289,-0.0017240818,-6.3671497e-05,-0.00057574033,-0.00027608899,0.0019830158,-0.0020476016,-0.0022342143,-0.00078350122,-0.00036199983,-0.00090455394,-0.00048755795,
-0.0040012543,0.0026734174,-0.001071187,-0.0035900359,0.00034241982,-0.0024926882,0.00044733668,-0.0060820669,-0.00082918435,0.0011532373,-0.00045845826,0.00041180416,-0.003961333,-0.004952979,
-0.0016524088,0.0014791059,0.0036978646,0.0018497141,0.0012784949,-0.00030421987,-0.00015322683,0.0027975893,0.0016836106,0.00097294115,0.00065733884,0.00052385521,-0.00033449187,0.003148786,
-0.0043883699,-0.00242674,-0.0033743804,-0.0095415264,-0.00014666081,0.0039200031,-0.00028334236,0.0010960294,0.0028675401,-0.0017156339,0.00081217827,-0.00055356874,-0.0071521731,0.00045136019,
0.0022537783,-0.0018372848,-0.0051044984,-0.0004398252,0.00229377,-0.00025186581,0.00051596418,0.0029866919,-0.0010791341,0.0029133396,0.0009597498,-0.0020048562,8.56798e-05,0.00059878889,
-0.0011122827,-0.0015866934,0.00074142278,0.0057930257,-0.0022524981,-0.00090546733,-5.2446495e-05,-0.00035950908,0.0015261028,-0.0012911018,0.00078282835,0.0048810051,0.0044116809,-0.0011370667,
-0.0028752133,-0.00079520599,-0.0019663014,-0.0054941092,4.9134822e-05,0.0001188858,-0.00099158808,-0.00060469567,-0.00064313914,0.00087383513,0.0017425154,-0.0017712464,-0.0042009464,0.0031352222,
-0.011606704,0.010703741,-0.021877629,0.054764502,-0.063299543,0.0063291544,0.016136212,0.06973299,0.00036671391,0.016371845,-0.036148615,0.021764608,0.020244603,0.014736997,
0.019278286,-0.032781249,0.073307888,0.025132756,0.021312078,-0.011969724,-0.004095545,-0.043515063,0.004225951,-0.002346406,0.094673011,-0.017458987,0.09578771,-0.069793041,
-0.027489868,0.01879211,-0.035754307,-0.032140555,0.10340443,-0.035025245,-0.002799551,-0.06109831,-0.0040640328,-0.041026231,0.025472318,-0.0092759755,0.002877519,0.0012316008,
-0.014082137,-0.01793971,0.0034069814,-0.09914134,-0.0027461859,0.018222607,-0.0083774343,-0.022672596,-0.023328463,0.011203437,0.0018976036,-0.0079116762,-0.068364848,0.012010379,
0.023452005,-0.0043256168,-0.012391618,-0.023397926,0.0086423654,-0.025280672,0.0099596332,-0.0032337609,-0.0034455196,-0.019954164,0.0047552253,-0.026449267,-0.0029041845,-0.018244092,
0.034186218,-0.048625335,-0.03376276,-0.026791898,-0.058030917,-0.050111105,-0.0059537633,0.085828273,0.010653418,0.012603027,0.05089321,0.0011794378,0.00056204209,0.046213753,
-0.06420629,0.059126564,-0.0088177744,0.028626088,0.11179268,0.015728373,-0.021007822,-0.044282912,0.024170299,-0.020659875,0.034153639,-0.040929025,0.0053381904,-0.00021293468,
0.043080629,-0.014828173,-0.0074656829,-0.020893741,-0.00091317382,0.021390848,0.014139722,0.016531912,-0.0021424402,0.0031838955,0.003277018,-0.021968682,0.030461446,-0.00074461865,
0.0018881086,-0.0053655861,-0.030010387,0.070697011,-0.028663863,-0.051337511,0.06031602,-0.057877531,-0.0053233163,-0.028783046,-0.0019773363,0.0056584278,0.032053671,-0.13694558,
0.0013143621,0.072996988,0.0023704958,0.03504464,-0.0045036206,0.014212264,-0.011083092,0.030307965,0.0019548139,-0.091369531,-0.046414392,0.03178078,0.088949282,0.01304214,
0.0015539254,0.0033968001,-0.044274902,0.024970768,-0.090080762,0.03051182,0.01145302,0.014001322,0.030105914,0.077287217,-0.038419378,0.04406732,0.056962742,-0.015365792,
-0.0058718703,0.014627072,-0.0058947759,0.029211089,-0.046757907,0.028329225,-0.015761994,0.012106747,-0.0056417366,-0.012012872,-0.011292481,-0.068104587,-0.017090931,0.06722542,
0.0082569966,0.037777759,0.0066874434,-0.0038287325,0.017737374,-0.022562715,0.0099347798,-0.025243443,0.0097384074,-0.032248815,-0.0034752003,0.0028968673,-0.033551621,0.01076332,
-0.0059802586,-0.0044949948,0.0073859749,0.067056751,0.015707078,0.017751811,0.012508344,-0.001781989,0.01200999,0.0312387,-0.00039358894,-0.051826606,0.083337408,-0.043184952,
0.07948638,-0.034600938,-0.063492011,-0.054763671,-0.028027757,-0.025345217,0.045934444,0.008546894,0.023199339,-0.012214256,0.0056279823,0.01594751,-0.082364228,-0.054547173,
0.36887898,0.17137991,-0.058967623,-0.41678067,-0.20544275,0.053586571,0.33374667,0.016399921,0.024823821,0.17494267,-0.30827517,0.04938864,-0.76383927,0.17710708,
0.010007295,0.006729297,0.010275188,-0.015290022,-0.019398255,-0.003430695,0.0029801661,0.0084118371,0.00019616241,0.0055759229,-0.00065168999,0.0027325662,-0.040137685,-0.012187226,
0.10776093,-0.14318212,-0.81174578,-0.47228244,-0.22352473,-0.076611042,-0.03366198,0.45845677,-0.17886496,0.19828663,0.02815031,0.26762569,0.42359035,0.29924856,
-0.0080957417,-0.014618334,-0.015379487,0.019467981,-0.0077727685,-0.0080859361,-0.0076870631,-0.0053133508,0.0038629888,-0.0058635112,-0.0026457155,-0.0034973388,0.040141249,-0.012781275,
-0.014267803,-0.000424631,-0.013890127,0.016234905,-0.015964024,-0.0050802382,-0.0018028399,-0.010544101,-0.0058527763,0.0080450279,0.0046179828,0.0089241323,0.0017007971,0.0070620068,
0.01683028,0.007840585,0.0037645569,0.01256979,-0.0067458979,0.0022745393,0.0057899551,0.0019030104,-0.0016983501,0.013621125,-0.0030981555,-0.0046813431,0.006270359,0.006723193,
0.24327841,-0.2226854,-0.51368288,-0.068797521,-0.091434385,-0.14373959,0.10895545,0.04823743,-0.1651954,0.093264167,0.13445232,-0.05202235,0.16723604,-0.15871182,
0.22207405,0.016031448,-0.049069613,0.30947029,0.15049403,0.024888983,0.10863886,0.047113935,0.012744891,0.090037258,0.0080427627,0.047069663,0.20502241,0.070045411,
0.79706512,-0.26611142,-0.32360026,-0.63790495,0.72460943,-0.7816837,0.22189143,0.41975563,-0.048354671,0.15177466,-0.25815922,0.33588232,-0.23559122,-0.29989414,
-0.021149574,0.0083628223,0.092065763,0.0075485249,-0.041227826,0.063785243,-0.015314154,0.039618288,0.017957491,0.0795915,-0.038593914,0.01853885,0.0018532477,0.014752835,
-0.19282,0.15881554,0.40674066,0.06709565,0.097074187,-0.083002225,-0.034010664,-0.12987514,0.03350017,-0.071383278,0.053697677,0.26355918,-0.15798415,-0.1151167,
0.052142945,-0.029628413,-0.15463915,-0.057324387,0.002281414,-0.082146384,0.028924526,-0.069557314,-0.076852604,-0.012692042,-0.0071272452,0.038453468,-0.099100211,-0.1222218,
-0.045412703,-0.0015339442,0.078539484,0.029001682,-0.032908803,0.021881522,-0.0073246782,0.02416485,0.027318776,-0.012012541,0.026346163,0.010778034,-0.032500683,0.094726476,
0.056335674,-0.0023859791,0.091721774,0.029837134,0.0070934272,-0.0050280742,0.024921412,0.040195861,-0.015711944,0.014987341,-0.0026979082,-0.012022601,-0.026048724,-0.11650685,
0.049311938,0.036220573,0.15153676,-0.022792392,0.090268842,0.064835648,0.038435715,0.026029611,0.033504536,-0.02710668,-0.035727644,-0.084701966,-0.03832656,0.012522233,
-0.068113285,-0.011509662,-0.029798527,-0.088263027,0.00046879884,-0.07094679,-0.037068722,-0.089083621,-0.0096738916,-0.029435561,0.040436664,0.07081812,-0.19113443,0.028127044,
0.039272554,-0.022564742,-0.051472338,-0.022903698,-0.02529621,-0.010933378,0.016582431,0.036963074,-0.0099835917,0.03398537,-0.0075719271,-0.0011852407,0.029193465,-0.065142825,
0.03544252,0.02055912,0.14663486,0.0041759318,-0.062506743,0.06723357,-0.011547508,0.085344633,0.045431728,-0.044162783,-0.034502865,0.096687245,-0.059350282,0.14351572,
-0.0044156726,-0.074669585,-0.13218438,-0.039775993,0.076568275,-0.10129561,-0.032427214,-0.037026652,-0.04141995,-0.045278902,0.052812933,0.029695215,0.031642988,-0.13961751,
-0.049353431,-0.076583581,0.038201823,-0.15224037,0.092208002,-0.071343255,-0.045431888,-0.067154891,-0.016074929,-0.058546723,0.15774495,0.19929132,-0.0097744781,0.16012173,
0.021855047,0.0098178658,0.19594425,-0.039396104,-0.021958153,0.042871144,-0.045708302,-0.07033156,0.047423154,0.011995805,0.030850817,0.010219332,0.048883285,-0.012193898,
0.0016525441,0.065881128,-0.053404488,-0.053659414,0.14282155,-0.084100405,0.012710136,-0.03094039,-0.041715297,-0.014809406,-0.03308032,0.035471287,-0.11289678,0.025496188,
-0.051019392,-0.021727722,0.1106441,-0.14554037,-0.05512794,0.041689751,-0.045115523,-0.021987839,-0.00012341364,-0.032016516,-0.0089886089,0.17214239,-0.093795682,-0.054813449,
-0.0016869001,-0.00046045735,0.0050597986,-0.001685782,-0.0016398487,-0.00012561835,-0.0019585521,1.5124929e-05,-0.00019892562,-0.00037782025,0.0016537155,-0.0039716192,-0.0016175978,0.0017240151,
-0.00044887564,-0.0035467555,-0.004547627,0.0025410063,0.0026342075,-0.0041737053,0.0013184929,-0.00064194378,-0.0018241881,-0.0005615487,0.00051417567,-0.0043926493,-0.0035799443,-0.0075198259,
0.0041866524,0.0001233412,0.0016389274,0.0021227443,-0.0019735106,0.00011563179,0.0011187706,-0.0039634808,-0.00082840338,0.0027009421,0.0036329692,-0.00086148198,-0.00095536172,1.7288635e-05,
0.0025706202,-0.0027149006,-0.0016718379,-0.0062259171,0.0011675148,0.00076373659,-0.0015926418,0.0063590359,0.00060405414,0.0002039183,-0.0012772711,-0.0028909828,-0.00072171436,0.0026014146,
0.004455317,0.0029934745,-0.0026362186,-0.0019149835,0.0041925663,-0.0025561868,-0.0008634657,-0.0033209078,0.0014465868,-0.0019792803,0.00070275717,0.00085508001,-0.00010873489,0.00032817218,
0.0049516126,0.00068144586,-0.0054711516,-0.0032039756,0.0057094707,-0.00086423565,0.0025582416,-0.0003454527,0.00066519045,-0.0030799928,-0.0014716464,-0.0043976318,0.0046959187,-0.004629165,
-0.0048478896,-0.0023852771,-0.0028448928,-0.0001862982,-0.00091143802,-0.0035180085,0.00028376086,-0.0045868298,0.0012323551,-0.00035609256,0.0030800619,-0.00060087684,-0.0034976387,-0.0026979302,
0.0010469227,0.00042012742,-3.8958932e-05,-0.0038333327,-0.00041669004,0.00015773143,0.0017392459,-0.0005154385,-0.0012877882,0.0041860253,0.00044283161,-0.0013921478,-0.0043300951,0.0039247853,
-0.00036406673,0.0016640979,0.00013621763,-0.014534925,0.0082307674,0.00058579586,-0.0012399495,-0.0021978851,-0.00082571583,0.001203081,0.002977574,-0.0028945629,-0.010081234,0.0066930839,
-0.00082409305,-0.0027844362,-0.010536682,0.0055514735,0.0042299632,-0.0032180573,0.0012038983,-0.00099819707,-0.0024458999,-0.0040443302,0.0029479725,0.00066572065,0.0059200262,-0.0027964574,
-0.0068591299,-0.0073859132,0.00019842352,-0.0046989643,-0.00014763154,7.1722509e-05,-0.0046583827,-0.0069306038,0.00052559351,-0.0043821812,0.0046499231,-0.0049675051,0.0070467288,0.00078067934,
0.004670234,0.0023564834,0.0023224884,-0.0035421171,-0.0013645799,-1.8670865e-06,0.00051371653,-0.00090027786,0.0027870439,0.0023484631,-0.0013752559,0.0017503199,-0.002968773,0.004410046,
-0.002544207,-0.0018652947,-0.0034245759,0.001053993,0.0033805864,-0.0013903879,0.0010461519,0.001684664,-0.003157741,0.00083173,-0.0011812795,0.0042120028,-0.0053129216,-0.0011768881,
0.0014590738,0.00051096603,-0.0026782811,0.0045028898,-0.0018770331,0.0035779692,0.00040698987,0.0016206618,0.0010028299,0.003912752,3.2406378e-05,-0.0072833487,0.0050328071,0.00041951123,
0.011951619,-0.040057877,-0.060564408,-0.052483597,-0.049568295,0.050865037,-0.00026305501,0.11269586,-0.020394972,0.036039528,0.013210814,-0.092522391,0.033361487,0.030339782,
0.021794821,0.026809668,-0.0071835238,0.074894559,0.03828362,-0.050389195,0.0094492123,-0.045447458,-0.013300007,0.024671127,0.011931932,0.041445296,-0.11000356,-0.017588634,
-0.045766865,0.037203132,0.033959944,-0.039042557,-0.023333605,0.014582743,0.01631281,-0.025924906,0.0073257273,-0.019787361,-0.017447114,0.0063257151,-0.021615584,-0.030083729,
0.010537497,0.013246951,-0.023762539,0.040066603,-0.088840652,0.054990942,-0.0066165049,-0.0034424516,0.021002425,0.043210484,0.0013625205,-0.042616112,0.10477356,0.014404582,
-0.011853166,0.0085160738,0.032304161,-0.053973867,-0.056976063,0.0091840595,0.028906792,-0.051315688,-0.015391253,-0.046728381,-0.0084689316,0.059003965,-0.060738133,-0.046434122,
0.072738304,-0.059739654,-0.0069527253,0.064732519,-0.12275734,0.028251074,0.028650566,0.048128623,0.006898264,0.028524146,-0.024036957,-0.011039897,0.19766462,-0.035795164,
-0.0026262859,0.10092574,-0.024668621,0.10136235,0.07201464,-0.088235467,-0.032905611,-0.023840675,-0.019700015,0.019576348,-0.047392887,-0.039734256,0.034692566,-0.065976151,
0.022582575,-0.017184671,0.032256599,-0.034329803,0.033125206,0.034477172,-0.016227775,-0.018726,-0.010158028,0.024752862,0.014081052,0.0037809691,0.0020904719,0.026162451,
0.012039546,-0.018739637,-0.068744687,-0.056875803,-0.040511488,-0.0037445952,0.0069770295,0.041287424,-0.013024433,-0.022337324,0.049754201,-0.057360603,-0.030269253,0.15901364,
0.061758385,0.038223355,-0.14238606,0.023790165,0.0869768,-0.051001268,0.036372779,0.068466076,-0.044712305,-0.043452292,-0.018627324,-0.065862628,-0.11435761,-0.063044908,
0.048641705,-0.00026764083,-0.10580422,-0.15773155,0.031227787,0.032675239,-0.059223707,-0.012946262,0.0020668453,0.0086460682,-0.057701454,0.063861936,0.039830865,0.023162029,
-0.056996827,-0.010636644,0.098924382,-0.039132445,0.042750654,-0.0060972595,-0.01431974,-0.10448683,0.0064917456,-0.088619287,0.066169177,0.071208088,-0.085707677,-0.028867161,
0.034550747,0.034024292,0.014784465,0.12627391,-0.014505792,-0.021085342,0.035936488,0.024734718,0.026763498,-0.0035863626,-0.029385576,-0.021002972,0.039248482,0.0024441658,
-0.054067662,-0.027254717,0.11740638,-0.088557723,-0.04363094,0.0056711942,-0.033782225,-0.044289857,0.0087213491,-0.027995683,0.033730639,0.046526638,-0.012256949,-0.026599883,
0.058167871,-0.045016376,-0.14026715,-0.11718093,0.11280997,-0.072120736,-0.047678993,-0.01693032,-0.00030714764,-0.03291896,0.069676992,0.059692069,0.026915344,-0.063371883,
-0.038713531,0.81730337,0.17282316,0.78905475,-0.20601907,0.54274037,0.076912737,0.38437049,0.28756956,0.49234755,-0.42467525,-0.5014245,0.11724259,1.3176126,
-0.015830851,0.010323539,0.00095202371,-0.00070666356,-0.0044584085,0.0037320375,-0.007690519,0.0079996187,0.0021112131,0.0024484294,-0.005998885,0.0053461995,-0.01215334,0.008439791,
0.81404069,-0.26227546,-0.2630037,-0.6067165,0.71887342,-0.72914323,0.22591397,0.43957504,-0.037373269,0.1542061,-0.26575383,0.29731054,-0.18727972,-0.30824488,
-0.0053445022,0.00011655345,0.011099434,-0.0063832966,0.01010195,0.0030330558,-0.0026924195,0.00084148953,0.0043606605,0.0021858608,-0.0017438797,-0.0057871143,0.0056183325,-0.0037742837,
0.0025485962,-0.008064785,0.0097667578,-0.014024926,-0.0057847922,0.0011018425,-0.0049538499,0.0055710468,0.00027203451,-0.002385046,0.0012080856,0.00049180413,-0.010945266,-0.0099329607,
0.0029673688,0.0038717413,-0.00044267429,-0.0042654687,0.0072272894,0.0039515778,0.0040080957,-0.0003058917,-0.0026078732,-0.0071742403,-0.0069342324,0.001874375,0.0018261382,-0.004867333,
-0.0021791198,0.082055716,0.0041739985,0.2875365,0.14149934,-0.022401939,0.01313753,-0.05623591,-0.036528011,0.029053459,-0.067116639,0.070698439,0.05953063,0.0093391571,
-0.0029417354,0.052874028,-0.11747413,-0.15584452,-0.026594697,-0.05893213,-0.022170852,0.056209567,-0.0078976015,-0.14598171,0.01322656,0.061914167,0.11288462,-0.0031468706,
-0.078638042,0.089539895,0.37143228,0.35047426,0.22684934,0.24564035,-0.090069785,-0.44594494,0.036805418,-0.52280275,0.2943008,0.050676064,0.59291536,0.077683305,
0.028006908,-0.07100005,-0.012668026,0.0026450096,-0.019938634,0.010960641,0.033487973,0.04139678,0.0051839739,0.012209433,-0.024344723,-0.064800957,-0.036925171,-0.044362994,
0.055455161,0.0036758698,-0.013113999,-0.053438691,-0.033935802,-0.062212371,0.0046069394,0.12622426,0.010270558,-0.04723559,-0.0070340361,-0.0302212,-0.02089755,-0.078686705,
-0.01154039,0.011983094,-0.058021951,-0.027001117,0.015236123,-0.0051287704,0.021098417,0.051225367,-0.035337096,0.023762539,-0.0073664467,0.016911261,-0.06072988,0.022906245,
0.013523385,0.0054177394,0.1105509,0.015609972,-0.070070213,0.0017981491,0.025976771,-0.046566671,0.0093040165,-0.023579232,0.0036542796,0.0012753528,-0.063879656,-0.067991814,
-0.0016261446,-0.015421006,-0.077213281,0.034791394,-0.0081648153,-0.007339708,0.016363315,0.035059555,-0.019702448,0.023075447,-0.010116232,-0.010719154,0.035188054,0.012054854,
0.014563378,-0.032093605,-0.048350826,0.019199747,0.0051760638,0.011971952,0.0082766776,-0.025968476,0.019431439,0.0049409531,0.001837916,-0.078204927,0.044675871,0.0092471454,
0.030727623,-0.034015989,0.010747171,-0.028113902,-0.038915289,0.013132958,0.0010838145,0.046842817,-0.0078145393,0.018149499,0.018730822,-0.0055326853,-0.025695559,0.05026692,
0.017736801,0.010703283,-0.040246575,0.0033010445,0.024504659,-0.006124413,-0.0072065983,0.011147407,-0.0063311662,0.023793052,-0.0039255324,-0.015617277,0.0079967739,0.0036117232,
0.066194569,0.010160512,0.049188519,0.12745235,0.049810835,0.038811322,0.0013270767,-0.014775804,0.038197064,-0.021232575,-0.012282131,-0.0030298986,0.15906493,0.054466676,
-0.080689888,0.12023561,0.027843578,-0.039626487,0.097391203,0.024328792,-0.0348781,-0.03556311,-0.017345449,-0.034333197,0.0022640621,0.0244956,-0.032121921,0.12282612,
0.066554578,0.033402001,0.054573423,-0.025558782,0.086614619,-0.03563427,0.016819894,0.0027733701,-0.050645846,-0.073121304,0.033441504,-0.034210431,-0.020228423,-0.039537765,
-0.033603602,-0.01283674,0.049353355,0.026411475,0.0070479322,0.015889092,-0.014645519,-0.081245896,0.033262623,-0.054188273,0.0405426,0.0029161181,0.029624495,0.020964364,
0.013113527,0.044950914,0.0072657681,0.063235907,-0.0034329011,-0.019322907,0.021708553,0.029226605,0.0022644712,0.034294432,-0.017118417,-0.040871122,-0.043284398,0.0044111999,
-0.041884952,-0.036712005,0.085815156,-0.00029562309,-0.010824342,-0.0021263121,-0.016421543,-0.027893179,0.037553506,-0.062080538,0.07928854,0.08571625,-0.014733578,0.0649157,
0.0017133175,-5.7264189e-05,0.0012722235,0.0030099821,-0.0035217858,-0.00020551486,0.00069317216,-0.0035504461,0.0045675906,0.00096816996,0.0030174915,0.0011774108,0.0035435227,0.0010763352,
0.001297352,0.0036415497,0.0016894129,-0.0030276794,-0.0019259374,6.5409502e-05,0.0012442904,0.0020687254,-0.00032708453,0.0017032799,-0.0020308119,0.0042177993,8.1477096e-05,-0.0047148146,
0.000580657,-0.00039429617,-0.00085165178,-0.0033762296,0.00070238984,0.0028499021,-0.00037728393,0.0011974259,-0.0001796959,-0.0015928093,-0.0011139526,-0.00049435485,0.0015916305,-0.0031879123,
0.0025870133,0.00097798152,0.0010922263,0.0041090574,-0.00073577213,-0.00023739141,0.00034997628,0.00012606873,0.0010241897,0.0017228209,0.0018309757,0.0032364642,-0.00063941302,0.00034817341,
-0.00057704393,-0.002734254,0.00043150492,-0.0031759631,0.002027211,-0.00043928869,9.6076724e-05,0.00038825792,-0.0007151446,-0.0021336451,0.0015883612,-0.00024431551,-0.0019769487,0.001086032,
-0.00040889532,0.0015848667,-0.0044092012,0.00087894384,0.0043633465,0.0023986302,-0.0013518748,0.0026925841,-0.00012366331,0.0019761225,-0.0014190867,-0.0049182133,0.0020893195,0.0051454206,
0.0021635494,-0.0017727617,-8.7128192e-05,-0.0010499431,-0.0018257016,0.00069322826,0.00090513317,0.00043452826,-0.0011212161,0.00083853829,0.0012382311,-0.0016721499,0.00026732123,-0.00206374,
0.00080941564,0.0020195404,-2.2214399e-05,-3.2672731e-06,0.0022509506,0.00051022093,0.00088324837,-0.0011026,-0.00026147478,-0.0011429849,-0.0013770923,5.9680356e-06,-0.0020918833,-0.00072035958,
0.001936828,-0.00066841429,0.00046371208,0.00019359539,0.0015359904,0.00047561432,-0.00034713616,-0.0016753622,-0.00035740335,-0.00040454211,0.0016937152,-1.6383548e-05,0.0022872031,-0.00016914661,
-0.0022750971,-0.0011578677,-0.0014542603,-0.0014526271,-0.00080398922,-0.0010865589,-0.0023233323,0.0019952575,-0.00072551811,0.0017432053,0.0050221685,-0.00088073488,-0.00060474913,0.0019662772,
-0.00065388742,-0.0020426849,-0.0011200556,-0.0039433106,0.0055899069,-0.0005411881,0.00011455506,0.0029758363,-0.001203276,-0.0011816381,0.00085426403,-0.0050074397,-0.0014036739,0.0008075874,
0.0018157542,0.0019362575,0.00076494384,-0.00093297886,0.0017534277,0.0033749486,-0.0008953288,-0.0020567934,0.0017168623,-0.00075821687,-0.0018663572,0.0023961819,0.0016702554,0.0007847536,
-0.00086968387,-8.2686304e-05,-0.0012111449,0.0018350244,0.00053397125,-0.0006370696,0.00018479328,-0.0020309792,0.00039942357,-0.00086936678,0.00092898886,0.00071277047,-0.0022272018,-8.6233488e-05,
0.00282376,-0.00206732,0.00020806082,0.001475618,0.0011650054,-0.0012017347,-0.00030061596,-0.00020229675,0.00022508559,-0.0015812324,0.00057167628,0.0017187529,0.0032474554,-8.4066466e-05,
0.00046904107,-0.036299069,0.10327401,-0.0025990214,0.014203106,-0.031374836,-0.011136554,-0.070554071,-0.017839174,-0.032190892,0.030177187,0.087561461,-0.035818135,-0.03158303,
-0.024054993,-0.058076891,0.089882211,-0.070016573,-0.0030753999,-0.030390711,-0.043706939,-0.061777739,-0.0054624552,-0.037971872,0.083760681,0.076002535,-0.03226237,0.078894903,
0.046611715,0.0016408558,0.0067659575,0.043078771,0.022025928,0.0047485135,0.00085889,0.030086512,0.0050632581,0.026261935,-0.012816615,-0.05268456,0.056892096,-0.0059041659,
0.019571688,-0.003283298,0.0015769254,-0.012756347,-0.016454432,-0.024296837,0.018737134,0.038528438,-0.012413235,-0.009521914,-0.0206836,-0.036421444,-0.059969701,-0.025362242,
0.018678623,-0.0047874213,-0.050689572,0.012715728,-0.0059342393,0.023947801,-0.0068507097,0.044861098,-0.0039725055,0.025477443,-0.013352038,-0.032401444,0.032662511,0.030929309,
0.029608427,-0.03429186,0.0049257013,0.025709493,-0.021065584,0.0047489798,0.0056249009,0.030556005,-0.01560496,0.011788924,-0.0090076663,0.0082970139,-0.00078603709,-0.066837406,
0.0046284937,-0.016205731,-0.035717744,0.044802399,0.0065650426,0.032030296,0.0048621697,-0.0013349226,-0.0084820718,0.024647046,0.0048174362,-0.017104815,0.092717864,-0.050519546,
0.0012029416,0.0012931119,-0.01309071,0.036094246,-0.018836749,-0.0077041791,0.010887457,-0.016790875,-0.0023067395,-0.019979793,0.010128498,-0.029452626,-0.02834972,-0.024537052,
0.0023090464,0.015687775,0.043905759,0.033490535,-0.00030511918,0.030189051,-0.0091648746,-0.030256445,-0.012526977,0.029330641,-0.0022798751,0.041129021,-0.003782062,0.023621339,
0.027457292,-0.0247876,-0.073668122,-0.025665349,0.031200947,0.0004005442,0.00052910535,0.035902443,-0.0054895001,0.026814737,0.0061757285,-0.044941751,0.008428035,0.025022279,
0.019768726,-0.12860252,-0.095906257,-0.040126117,-0.04546489,-0.018966512,0.0021399818,-0.019906758,-0.013895974,-0.03371664,0.056754718,-0.059409353,-0.0065821284,0.027993833,
-0.011217843,0.012657476,0.014009792,-0.068653501,0.029416272,-0.021930954,0.019930284,-0.014021133,-0.012130299,-0.037656568,0.0074888922,-0.0038311857,-0.049444448,0.0022994034,
-0.0035462887,0.010078794,0.0019199327,0.038955867,0.034045334,-0.0091975596,0.0046554923,-0.017771749,-0.0096898838,-0.011569754,-0.0030726605,-0.029707924,0.07022438,0.0065987791,
-0.012903773,0.011436447,0.054212552,-0.023846026,-0.010063942,0.02304999,-0.0071000619,-0.010505374,0.0074346586,0.0067643405,-0.0099613476,0.053975621,0.018445871,-0.00036302798,
0.014027816,-0.05452567,0.043585703,-0.0096862147,0.078052053,-0.011988396,0.0046759351,-0.010859264,-0.013012716,0.0028219181,0.021891508,0.061240873,0.018011949,0.019387139,
-0.21467986,0.30750835,0.049353527,0.52526655,-0.13857561,-0.26773748,0.19702638,0.17653207,-0.022033948,-0.048023927,-0.20139409,0.072157441,-0.36546338,-0.54259155,
-0.0063027278,-0.0065298332,0.0014317726,0.014819718,-0.010800175,-0.0066302466,0.0075108761,-0.0073326977,0.0028339999,0.0048063846,0.0038008481,0.002456383,-0.014061608,-0.003737307,
-0.074313119,0.073480493,0.34164134,0.36029165,0.22537945,0.24621065,-0.086705944,-0.43488714,0.035377576,-0.51574968,0.28306195,0.031750787,0.59181346,0.093422906,
0.0038492733,-0.0048165645,-0.0089878763,0.012335675,-0.0073869153,-0.0054213397,0.0084146502,0.0091359682,-0.00035991535,0.0054144782,-0.0033371075,-0.010435941,-0.0027865912,-0.016285814,
-0.0015719165,-0.0016486289,0.0013441094,-0.021447356,0.0066447219,-0.0043876159,-0.0013358179,0.00050024039,-0.0032962618,-0.003217162,0.00059601831,-0.0049455246,-0.016689736,0.0060952553,
-0.0022298882,0.0020589837,-0.00025689793,-0.00061760692,-0.0027795231,-0.0019087818,0.00021770118,-0.0021918243,0.0012713659,0.0018138798,0.0023224234,-0.00062535657,-0.00017233661,0.0023307663,
-0.068526878,0.042724198,-0.037357453,-0.25614906,0.040557155,-0.029871092,-0.039635952,-0.13811773,0.047034481,-0.0096552664,0.06727721,0.048016841,-0.07559141,0.013508916,
0.023263026,-0.086886424,0.10007017,-0.12909731,-0.02743693,0.024005805,-0.06216162,-0.0072137276,0.013308784,0.011059843,0.0094773351,-0.0048002712,0.018330428,0.041197394,
-0.3546509,-0.081829301,0.12551248,-0.82295742,-0.038085367,-0.08845064,0.068309763,-0.55020297,-0.052473909,-0.094804586,0.031574426,0.37440271,-0.91427167,-0.54269221,
0.00014833412,-0.02663017,-0.01846228,-0.061393177,0.025917095,0.00048524994,0.00033494344,0.0084353267,-0.0056734417,-0.00058202917,0.035391969,-0.030523091,-0.014950443,0.066780605,
-0.046106831,0.0066304864,0.1038831,0.15332192,0.0097415275,0.0038698908,0.047646124,0.015560631,0.0084414456,0.031496091,-0.10428704,0.12463115,-0.033792754,0.026369588,
-0.014125751,-0.021623129,0.0096278418,0.032800817,-0.03622682,-0.030853545,0.011551231,-0.017699933,-0.012784723,0.0015409305,0.026822105,0.052861116,-0.031693834,0.0031974254,
0.0051500459,0.012272742,0.0019323827,-0.040654593,0.052029621,0.014679095,0.0034227655,-0.016579596,0.0061412472,0.011973178,-0.0038961968,-0.031206953,-0.0093653855,0.001155793,
-0.044976866,-0.017950169,0.020417048,0.045539002,-0.021381151,-0.005047048,-0.010659543,0.0023162345,-0.012573007,-0.0041785458,-0.016396145,0.040137224,-0.014241766,-0.033104348,
-0.031564242,-0.019506504,0.06649824,-0.029493727,0.030844685,-0.002904939,-0.013120729,-0.019689002,0.0050425562,-0.019913206,0.0059145925,0.045355369,-0.018812975,0.029708901,
0.030975185,-0.046279601,-0.063608378,-0.019108928,0.022612961,-0.008808346,-0.0084729214,0.011547438,-0.0087180877,0.029119228,0.020518548,-0.061709658,-0.0053084796,0.0092370995,
-0.032686786,0.022728903,-0.00049471009,0.0019801044,0.0034830881,0.01354967,-0.013227507,-0.027940178,0.002770098,-0.007481121,-0.00047475244,-0.037297724,-0.0094096464,0.0087788905,
0.054902055,0.024467172,0.0063723389,0.16054074,0.11633062,-0.019383917,0.022392496,-0.0022558005,-0.0194461,-0.067436017,-0.023090656,0.063492936,0.10473417,-0.10598206,
0.023755332,-0.030207746,-0.029332911,-0.0021856859,-0.061520423,0.016349158,-0.0068520707,0.027894405,-0.0059337091,0.00054200936,0.050617169,0.026827553,-0.038441555,0.035942057,
-0.077325423,-0.027159325,-0.024976906,0.057170747,0.063154475,-0.005799289,-0.0058576639,-0.1088485,-0.032562549,-0.002495357,-0.039101221,0.01750547,-0.0077796693,0.095794103,
-0.018968465,-0.0063517817,0.027327263,0.050765374,0.022662929,-0.011005011,-0.0042567167,-0.0090112803,0.002525783,-0.0046279931,0.030148616,0.031861343,0.0095879207,0.053483922,
0.041361484,0.018655539,-0.0041919298,0.022328805,-0.032145872,0.011066155,0.0056522358,0.021806818,-0.0025835571,0.015964772,-0.037529325,-0.030543381,-0.017058511,-0.0365152,
0.056160062,-0.023899754,-0.015702402,0.061670006,-0.017881865,-0.031165578,0.011383941,0.027554215,0.01308141,-0.01658603,0.030605749,0.020703865,0.1138176,-0.016778017,
0.0031117037,-0.0012289449,-0.0015296382,0.0055674044,-7.5416061e-05,0.0020927456,0.00062358426,0.0024195811,-0.0006945213,0.00085343594,-0.0016020986,-8.5920834e-05,0.0038114466,-0.00074654978,
1.245918e-05,-0.0030249485,-0.0045945771,-0.0028767782,-0.00036440668,-0.00084468542,0.00056577187,0.0011581447,-0.00015569999,0.00036791555,-0.0013652059,-0.0031176653,-0.0046496156,-0.0013077883,
-0.0031896584,0.00067677109,0.00090878657,-0.0046452346,-0.0011173204,-0.00084111492,-0.00037705622,-0.0017779972,-0.0010312356,0.00043077545,0.00054253385,0.00060747651,-0.0058534743,0.0017634261,
0.0013471095,-0.00038070676,4.2563433e-06,0.0030510498,-0.00096210871,0.00084217283,-0.00028798791,0.00044123449,0.00056226666,0.00074581354,3.7542105e-05,-0.0019094068,0.004195847,-0.0013740144,
0.00092884498,-0.00047198494,0.0049500246,-0.0012784305,2.929108e-05,-0.0002801655,0.00065925677,-0.0025074861,0.00017957283,-0.0013695041,0.0011215033,0.0025472446,0.0017685438,-0.0015739339,
-4.8953192e-05,-0.00019952393,0.0055775386,0.0015525981,0.00046044811,0.00010843905,0.00012780173,-0.0034769534,0.0014246263,-0.00020645707,0.00075609621,0.0073981429,-7.6566613e-06,-0.0038935538,
0.0015818814,-0.0016635255,-0.0052175939,0.0028890956,-0.0023249799,-0.00081148226,-0.00064307008,-0.0011570299,-0.00059221105,-0.00087644365,0.00059396991,-0.0036900678,0.00109394,0.00065146171,
-0.0013941318,-0.0015261578,-0.0012456093,0.0018274702,-0.0012600038,-0.0023946171,-2.6550779e-05,-0.0012101441,-5.3255742e-05,-0.00019336971,0.000894876,-0.0016812485,-0.00054815132,-0.00062950817,
0.0015381991,0.0017983769,-0.0011502472,-0.0019872049,-0.003600445,0.0017284669,0.0019058378,-0.0011501632,-0.00036085078,-2.1294412e-05,-0.00017031842,0.0031941139,-0.0024583847,-4.2566682e-05,
-0.0021992585,0.00067752743,0.001338335,-0.0026836702,0.003306865,-0.0009576902,-0.00038843159,-0.0031901121,-0.0018293471,-0.00086600864,4.5131358e-05,0.0020213486,-0.0017406368,0.00072814753,
0.0035129043,0.00223774,-0.00095196533,0.0059781381,-0.00082498087,-0.0027738703,0.0015368616,0.0044392026,0.00010757513,0.0033852511,0.00081377001,0.00038023698,0.0025198766,-0.0046204071,
0.00029476816,0.00065980015,0.0034846159,0.0022451167,-0.0022870253,4.2584135e-05,4.5367436e-06,-0.00037905915,0.00081916945,0.0011747577,0.00066117322,0.00091341599,-0.00055196842,0.00081744842,
-0.0020431611,-0.00073017456,0.0044904882,-0.0019341489,0.0005958788,0.0013676218,0.00053506137,0.00055359739,-0.00026083638,-0.00066513745,-0.00016715046,-4.9934889e-05,0.00032372806,-0.0018745101,
0.00097515847,-0.00035556666,-0.0031109675,-0.0030688614,-0.00029626647,0.00036648089,-0.00047608104,0.0020717736,0.00012532998,0.0019171321,-0.00024300561,-0.00265438,-0.0013615541,0.0011525277,
0.017856506,0.00084796465,0.045861852,0.012957113,-0.0052620422,0.024596102,-0.020848122,-0.006838444,0.026661451,0.010296968,0.020409337,0.01122953,0.034576841,0.033355865,
0.014796845,-0.0178707,0.027234762,-0.054101818,0.022645484,0.0092527481,0.0093152512,0.029074575,-0.024596066,-0.00377271,0.017849342,0.014485939,-0.026902665,-0.013272483,
0.014992273,0.0069394361,-0.0051132663,0.013884351,-0.010192194,0.0096949502,0.003292885,0.031332598,0.00047035057,0.0069882669,-0.017048074,-0.012997443,0.018907678,0.01784061,
0.022790593,-0.00049562134,-0.016260929,-0.017662874,0.023959585,-0.0082855268,0.0044995761,0.013937508,0.001816438,0.015853197,-0.0055904261,-0.008382955,0.015702474,0.01805452,
-0.028326504,0.0010955691,-0.051902164,0.00030627366,-0.047099866,-0.014017954,0.0038630932,0.0098198619,-0.011883524,0.026745095,-0.014289567,0.012803288,-0.07140587,0.012730288,
-0.057496021,0.012330773,-0.048284683,0.029874557,-0.075621744,0.0095518678,-0.021307926,-0.046339339,-0.001367795,0.04942494,0.01021829,-0.02056954,0.0022495862,-0.025509701,
-0.10218821,0.0088362961,0.13337136,-0.067233619,0.01775472,-0.0056392786,0.0018821395,-0.043535712,-0.024677348,-0.022060055,0.0043271757,0.12853798,-0.10374802,0.032641314,
0.016948946,0.012518447,0.0092491682,-0.023517334,0.0086461036,0.017436584,-0.0012385429,0.016978183,0.0025345386,0.007718941,-0.0039590177,0.0049060909,-0.029068005,0.021636593,
-0.033441363,-0.00074419731,-0.016036981,0.044091147,0.01342544,-0.020458733,0.0055023132,0.031453145,-0.02539713,-0.0090373076,-0.039084061,-0.038224049,-0.021692792,-0.0020948345,
-0.015584838,0.059045569,0.050480258,0.084332678,-0.045857218,0.016003333,-0.0010769124,0.019250855,0.00044732147,-0.0028348412,-0.032874296,0.060776121,-0.010064136,0.01116138,
-0.022615909,-0.0068935839,-0.02638054,-0.029677508,-0.010784976,0.0039813643,-0.0035038534,-0.0038829628,0.0030476617,0.016249999,0.009725411,-0.024659191,-0.021386999,-0.026487738,
0.00039752654,-0.016233268,-0.025010051,0.017250664,-0.0020863892,0.0003280796,-0.0048361001,-0.017325254,0.002129141,0.0029799292,-0.0026188657,-0.0089362052,0.018319413,-0.012492157,
-0.015929469,0.010912387,0.0013293749,-0.048509514,0.0073351908,-0.016840906,-0.0016427946,-0.016815717,-0.0027397161,-0.014787467,-0.0071377941,-0.00096058701,-0.048324015,-0.036054478,
-0.023622182,0.032954657,0.017802573,-0.015882921,0.050236458,-0.011993687,0.009132362,-0.0082502666,-0.010519354,-0.017543644,-0.017447715,-0.00037671911,-0.058592274,0.020305573,
0.0034733179,0.0065578232,-0.082122036,-0.047881197,-0.059758086,0.002593159,0.019937472,-0.0086995606,-0.0070888873,0.025718892,-0.029294086,-0.084156525,-0.064591836,-0.050519351,
-0.26023439,-0.09113165,0.14323345,0.44170648,0.24251544,0.078117035,-0.12342605,0.26428346,-0.088324875,-0.037304764,0.048933101,-0.089595728,0.63245478,0.5849521,
-0.00044270395,-0.00047248718,0.0047803832,0.0040955073,0.011546598,0.0098046718,-0.0030242251,0.0050208528,-0.00044101806,-0.0041664338,-0.0010750777,-0.0055913772,0.015537191,0.015069681,
-0.38530981,-0.088376779,0.16027016,-0.8126539,-0.033714814,-0.084628165,0.047874771,-0.56193412,-0.048125502,-0.088741614,0.040345401,0.40283234,-0.90369098,-0.51986956
};

/* B15 causal transfer observer. EMA histories indexed by accepted frames only.
 * Build signed axial variables (sagittal plane), unsigned lateral motion, and
 * relative fore/aft movement of the loaded leg. Never use contact truth. */
#define B_SIG 24
#define B_WIN 72
static void feature_b(const double *o,double *a,double *x){
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double dx=l.reach-r.reach,mid=.5*(l.reach+r.reach)-6.;
    double side=clip1((l.down-r.down)*.125,1.);
    double ds=fabs(side), fore=dx*side;
    x[0]=o[3]*10.;
    x[1]=o[1];
    x[2]=fabs(o[4])*10.;
    x[3]=fabs(o[0]);
    x[4]=o[0]*side;
    x[5]=o[4]*side*10.;
    x[6]=clip1(mid*.07,2.);
    x[7]=fore*.025;
    x[8]=fabs(dx)*.025;
    x[9]=ds;
    x[10]=clip1((l.down+r.down-232.)*.09,2.);
    x[11]=clip1((l.toe+r.toe)*3.,2.);
    x[12]=side*clip1((l.toe-r.toe)*3.,2.);
    x[13]=side*(o[9]+o[18])*2.2;
    x[14]=side*(o[37]+o[46])*2.2;
    x[15]=clip1((o[23]-o[32])*.18,2.);
    x[16]=clip1((o[24]-o[33])*.18,2.);
    x[17]=clip1((o[22]-o[31])*.18,2.);
    x[18]=(o[36]-o[45]-o[8]+o[17])*2.;
    x[19]=(o[37]-o[46]-o[9]+o[18])*2.;
    x[20]=(o[38]-o[47]-o[10]+o[19])*2.;
    x[21]=o[48]*4.;
    x[22]=fabs(o[50]);
    x[23]=fabs(o[2]);
    for(int j=0;j<B_SIG;j++){
        double v=clip1(x[j],3.);
        a[50+j]+=.3*(v-a[50+j]);
        a[80+j]+=.085*(v-a[80+j]);
        x[j]=v;
        x[B_SIG+j]=a[50+j];
        x[2*B_SIG+j]=a[80+j];
    }
}
API void feature_batch_b(const double*o,int n,int len,double*x){
    for(int i=0;i<n;i++){
        double a[296]={0.};
        for(int t=0;t<len;t++)feature_b(o+51*(len*i+t),a,x+B_WIN*(len*i+t));
    }
}

/* v2.b.forecast, q09-only inertial prognosis. */
static const int sb_idx[]={0,1,2,4,6,7,9,11,13,18,19,20,24,25,26,27,30,31,32,35,37,48,50,51,54,59,72};
static const double sb_model[2][2115]={
0.12791588,-0.017678674,0.4138195,0.5130854,0.18404593,0.3086067,-0.4635335,0.1085761,0.53346662,0.73361919,-0.40493123,0.033233203,-0.0081547211,-0.43085773,-0.98526871,-0.0055797841,-0.0018428306,-0.0040904514,0.064894959,-0.37328402,0.077340135,0.73529903,0.64816456,0.94976405,0.12568605,-0.014132067,0.41144735,0.50207378,0.1831198,0.30986233,-0.46016399,0.10849114,0.5247784,0.73113865,-0.40707089,0.033100694,-0.0096474009,-0.4291225,-0.98070625,-0.0030006091,-0.0053091378,-0.0018217613,0.063992039,-0.36905009,0.076151086,0.72895697,0.64106563,0.93330177,0.11610454,-0.012757179,0.40535415,0.47770871,0.17154179,0.30589565,-0.44581056,0.10579221,0.50153415,0.7112749,-0.41030238,0.036424424,-0.010044328,-0.41003752,-0.94466851,-0.0015949405,-0.0061717791,0.00013179864,0.067856878,-0.35779947,0.077459386,0.70353918,0.61438612,0.88656491,2.7282301,2.4959467,3.6339475,2.6591444,2.2468851,3.1163804,1.926759,2.0066368,2.4850697,2.9540962,2.9634381,1.7127766,2.0011476,1.8749668,1.1435408,2.1663269,3.2735911,2.4574186,2.0793715,1.6472436,2.3913841,3.4254225,1.3785526,1.216228,2.9910053,4.2815549,4.8817808,4.1017123,3.7948273,4.2679811,2.1380022,3.0804186,3.1572965,4.2173082,3.9734913,2.0850186,2.9754536,2.7570889,1.7218912,3.8221945,6.2936461,4.3079861,3.6059458,2.7833942,3.9627791,3.4376396,1.3883648,1.4952745,3.8182303,9.6381106,7.6094221,5.2936685,7.1242883,6.7163766,2.6189947,6.2813596,4.262784,4.8987588,5.8397434,2.897121,5.586026,4.018277,2.4324523,11.689161,12.5,12.5,8.5230977,6.7246966,8.3500193,3.4494077,1.4233011,1.8152975,-0.0041974107,-0.0007806199,-0.00026501235,0.00048967679,0.00067191361,-0.0016062018,-0.0016416512,-0.0021437875,-0.00071934132,0.0010855893,0.0015024628,-0.0011970003,-0.00088738127,0.0011150673,0.0012478231,-0.00085587599,0.00079169048,0.0012379698,0.00080071862,0.00063977885,-0.00092430296,0.00014892164,0.0013528332,0.00098380932,0.00016782375,0.00015983112,-0.0022985879,-0.00012904633,0.0012326707,0.00017328471,0.0024548652,0.0011275372,-0.0018209137,-0.00050089024,-0.0022092819,-0.00019503323,0.0039223863,0.0014154755,-0.0018440983,0.00017342646,0.0025449035,-0.0035652569,0.00040496,0.001590161,-0.00096998763,0.0012274897,0.0012016669,0.00043864347,-0.003539131,0.0028870706,-3.2678169e-05,0.00027435104,-0.00054542865,0.001468881,0.0049245948,0.0027385477,0.0017341502,-0.0017842116,0.00022145152,0.0013787783,-0.00058845315,-0.0022201702,-1.1507274e-05,-0.0019487478,7.632737e-05,0.0018845647,-0.00039214423,0.0011499187,0.00071116325,-0.0006670047,-0.0018480775,-0.0026130403,0.00041818095,-0.0007806199,0.0034955233,-0.00021449042,-0.0025295935,0.00042035703,0.0030756662,-0.0016614714,6.7189801e-05,0.0025176691,-0.0013716263,-0.00012633756,0.0016662221,0.0011913041,-0.00019974708,0.00038647744,-0.0026559305,0.0011754514,0.0042158758,-2.9647041e-05,-0.0031833033,0.0013376277,0.001627058,0.001591559,0.002730873,8.944469e-05,-0.0010890604,0.00017660512,0.0024203165,0.00090273571,0.00090727679,0.00026865652,0.0016456885,-0.0013886796,-0.00066159123,-0.00048153616,0.0014109609,0.0018743332,0.0013500414,-0.0037907094,0.0027873783,-0.00029349738,0.0016417981,-0.0014568877,-0.002658078,0.0031713654,-0.00036047331,0.00058260781,-0.0060751213,0.0010812979,0.0026572583,0.00010391417,0.0020906743,0.00079578113,-0.0020758059,0.0018070364,0.0010467964,0.00093261783,0.0028579443,0.0013697223,0.00050336169,-0.0023235102,-0.0028786127,0.0015236893,-0.0024431537,-0.0034006186,-0.0010884878,-0.00079389003,0.0001854104,-0.001578515,-0.00066828631,-0.0008374895,-0.00049096455,0.0017230253,-0.00026501235,-0.00021449042,0.002677106,-0.00062913073,-0.001379245,-0.0016996225,0.0021050744,0.00028293193,0.0014643847,-0.0007528208,-0.00021619954,-0.00048210784,0.0020916537,-0.0015378714,0.0034507792,-0.00041159313,-0.00013236701,-0.0011952791,-0.00030196846,-0.00073435657,-0.00031701964,-0.0006644176,-0.0012948723,0.0033088563,0.00062390202,-0.001608959,0.0019887654,0.00089918761,-0.0016159574,-0.0013746535,-0.00027828715,-0.00030632454,0.0023683429,-0.0016953374,0.0037666492,0.0010859967,0.0021577048,6.7039962e-07,0.0022966328,0.0024255942,-0.00011812523,-0.0015084524,0.00042002737,0.0017974686,-7.4957118e-05,0.00045749369,-0.00094726712,-0.00043160652,0.00022662509,6.2580883e-05,2.7150492e-05,-0.0027680353,0.0020414972,0.0014444416,-0.00072834475,-0.00091767855,-0.0015856939,0.00086877342,-0.00048032105,-0.00062326086,-0.0018657205,0.0023803337,0.00016987099,-0.00034136403,0.00070215807,0.00033765692,0.0010056639,-0.00090207015,-0.0016584779,0.0025099735,0.0017107291,0.0015067258,0.0034197512,0.00067191361,0.00042035703,-0.001379245,0.00080683574,0.0010839398,-0.0018559187,-0.0012011167,-0.00059745508,-0.0019324737,0.00019044946,0.0015507529,-0.00052627384,-0.0062015193,0.0010705555,-0.0042968421,0.0016594664,-0.00037385802,0.0030969886,0.00019282221,0.00027554794,0.00074593515,0.00018323142,-0.0016220097,0.00078785407,0.0026898189,-0.00082967827,-0.00099968723,-0.0012720901,0.0021906695,-0.00066823384,-0.00012964166,-0.0014798684,0.00010299115,0.00014683792,-0.0040276993,-7.0420231e-05,-0.00080301801,0.0029484758,-0.0031652329,-0.0024619839,-9.0911671e-05,0.0013786083,-0.0034876487,0.002012674,6.7154363e-05,0.00031548312,-0.0013344413,0.0016621276,0.0012935423,-0.001372009,0.0010098531,-0.00022287999,0.0032643252,0.0011950878,0.0018765111,0.0027251255,0.0010571381,-0.00069902304,0.0024956083,0.0019832504,0.004974495,-0.0031238613,-0.0019830935,0.0014209706,0.0013719128,-0.0024316022,-0.00086541984,0.005396097,-0.0027005817,-0.0019234291,-0.0017896442,0.0017506576,0.001020246,-0.0016416512,-0.0016614714,0.0021050744,-0.0035544155,-0.0012011167,-0.002091192,0.0054672155,0.00059045515,-0.00037277071,0.0012342868,0.0025422018,-0.0033469778,-0.00065423276,-0.00011650535,0.0021060735,0.0020886378,0.00048540909,-0.0020218681,-0.0011593574,0.0023980792,-7.3715522e-05,-0.00093761608,0.00083478329,-9.2342837e-05,-0.0048017826,-0.0015191095,0.0020677672,0.0007544097,0.00018395345,-0.0042419953,0.0014150857,-0.0012391125,0.0016582328,0.00045210291,0.0079311719,-0.0041396891,-0.0044872446,0.00039385897,0.0052938712,-0.0010080973,0.0032589253,0.0005832226,-0.0014568311,0.001796555,0.0015794415,-0.00082329118,0.00061529369,0.00080643909,-0.003671754,-0.0022796956,-0.0017330682,-6.3317241e-05,0.00086213061,0.00088859354,-0.0006128774,-0.0016185352,-0.0041925769,0.00011915854,0.00061501343,-0.0024292755,0.0012026492,0.0031762965,0.0026344628,0.0036008495,0.00082872516,-0.00085631057,-0.0008959412,-0.00051100106,0.00072073598,0.0014095146,-0.00010103599,-0.0012163708,-0.0025499884,-0.0021437875,6.7189801e-05,0.00028293193,-0.0013034649,-0.00059745508,-0.0017593711,0.00059045515,0.0014530936,0.0014274873,-2.7584009e-05,-0.00041407357,-0.0016666335,-0.0064524795,-0.0012099198,0.0019766186,-0.0019889404,0.0040442117,-0.00091068848,-0.00012620522,0.0012564761,0.00053405897,-0.00084568332,-0.00091291553,-0.0010473759,-0.0019328822,-0.0028049358,0.001872069,0.001927928,-0.00035078903,0.0015861142,0.000119778,-0.0025306868,0.0012473087,-0.0002105328,0.0034919526,-0.0023909127,-0.00015395784,9.3459353e-05,0.0026967683,-0.00030017915,0.0007157832,-0.0031252418,-0.0034228228,0.0015931999,-4.5987713e-05,-0.00081178934,-0.00061787624,0.0034971267,-0.0011023131,-0.0034379093,-0.0015852321,-0.00046897745,-0.0036949578,-0.00080688141,-0.0012861779,0.00086499666,-0.001367481,-0.0015921227,-0.00022885258,-0.00030205474,0.0027484804,0.00080113954,0.00024279323,-0.00065927434,-9.7997917e-05,-7.041317e-05,-0.0033436242,-0.00017611195,0.0012599608,-0.0023029465,0.00010693279,0.0040144376,-0.0033297988,0.0010855893,-0.0013716263,-0.0007528208,-0.0026414539,0.00019044946,0.0026916083,0.0012342868,-2.7584009e-05,0.00032487862,-0.0011546276,-0.001218692,1.0088065e-05,-0.00078034935,0.0019215158,-0.0005712246,0.0015911566,-0.00095585217,0.0006080962,0.0033650849,0.0010812465,-0.0014032326,0.00040056411,-0.00026518302,-0.0017077646,0.001459213,-0.0014884939,-0.00064140063,0.0018429787,0.001730592,0.002065573,0.00069012805,0.0018554681,-0.0014851842,0.0043825167,-0.0022215453,0.0010035976,-0.00082975865,0.00124692,9.4403719e-05,-0.00017505714,-0.00064123053,-0.0011706364,-0.0011021806,0.0004978836,-0.0027027129,0.0026040777,0.00012455658,0.0012487917,-0.00060732739,0.0009703937,-0.00013052579,0.0019550707,-0.00065650981,0.0032993852,0.0010306041,-0.001192149,-0.0017603199,-0.00072135573,0.00087068765,0.0011374122,0.00070426498,0.00075535575,0.0023653644,0.0023155632,0.00056981515,0.0017198045,0.0023952152,0.0018561104,0.0015476305,-0.0019563538,0.00024081204,0.00051952286,-0.0018575999,-0.0011970003,0.0016662221,-0.00048210784,-0.00098179263,-0.00052627384,0.002748122,-0.0033469778,-0.0016666335,-0.0003379567,1.0088065e-05,0.0012390156,0.0013669065,0.0027390779,0.00042599243,0.0023626312,-0.0025834816,0.0024712655,0.0030064688,-0.0013568788,-0.00050874376,0.00033420854,-0.00089015741,0.0010503724,-0.00092984823,0.0010490423,0.0022198115,-0.00051263931,-0.00020105483,-0.0006982955,0.0033711243,0.00082927508,0.002669931,-0.003100918,-0.00058627079,0.00048128565,0.00015903307,0.0015626407,-0.00031134391,0.0011156091,0.000233164,0.0017563907,-0.00043761766,-0.00039928353,0.00022318491,-0.0013152093,-0.0013731016,0.0012701918,0.0013020584,-0.0012112555,0.0026620443,0.00032311328,0.00085477879,-0.0011495182,0.0012391284,0.0021380804,0.00076190165,-0.0031272366,0.0015682382,0.0010453842,-0.0016929762,-0.0041486523,-0.0016646966,-0.0013060218,-0.0029428371,0.0031343763,0.0036862994,-0.0030340169,-5.4243339e-05,0.0027044244,0.00098313344,0.0020830661,-0.0037466271,-0.00082631766,0.0011150673,-0.00019974708,-0.0015378714,6.4738534e-05,0.0010705555,0.0018801672,-0.00011650535,-0.0012099198,0.00063799614,0.0019215158,0.0032021237,0.00042599243,-0.0024099251,0.0017890324,-0.0056401795,0.00027621053,-0.00099038397,0.0022019098,-0.00039973651,0.0018419908,-0.00068474679,-0.00061206813,-0.00094776775,0.00026046041,0.0002320587,0.001057409,0.00020104041,0.00085317121,-0.00077475212,0.00080467069,0.00027126627,-0.0027419787,-0.00049438713,-0.0035955074,0.0036493987,0.00029594491,-0.0018529528,0.0019650509,-0.0010677136,0.0015186212,0.0006182042,0.0019055636,0.0037119068,0.0041887923,-0.00078487648,-0.00027303018,-0.0012221573,-0.00083834205,0.0023864605,0.00041227436,0.00040194605,0.00033803889,0.0006817904,0.00092798586,-0.00023546819,-0.0015068451,0.00042902388,0.0015933076,-0.0014637292,0.0010513814,-0.0024973475,-0.00052785554,-0.00066487839,-0.00035923548,-0.0011121673,0.0014079811,0.0020829846,-0.00017144173,-0.00011670782,0.0055773368,-0.00077109883,-0.00089935706,0.00080551922,0.00080071862,-2.9647041e-05,-0.00030196846,-0.0029748876,0.00019282221,0.00029927434,-0.0011593574,-0.00012620522,-0.001268814,0.0033650849,-0.005122007,-0.0013568788,0.0066087784,-0.00039973651,0.0036665867,0.0021081032,-0.0028209951,-0.0021610775,0.00032216578,-0.000780716,-0.001922017,5.2831046e-05,0.00010304604,0.0013498971,-0.00015348224,-0.00094860684,-8.252833e-05,0.00071025981,-0.00037565728,-0.0026422049,-0.002909136,0.0029957074,-0.0022507615,0.0016557046,0.0048712023,0.001768353,0.0031850481,-0.0037595128,0.0042894667,0.0028781795,0.0010973778,-0.00076329326,0.0037252969,-0.0015408296,-0.0013486944,0.00095450107,1.4651353e-05,0.006070364,-0.0037507229,0.0039585572,0.00078260682,0.0014286286,-0.00010194959,0.0018736482,-0.0007110227,-0.0010320541,-0.0018057026,-0.00012992268,-0.00052576132,0.00021554328,0.00052233631,-0.0017553678,0.0039439177,-0.00085003395,-0.0010235834,0.0030666628,0.0017913689,-0.0032442561,0.0043641682,-0.0012335759,-0.0014830387,-0.0036207141,-0.0018789948,0.00063977885,-0.0031833033,-0.00073435657,0.0022127181,0.00027554794,0.0022220202,0.0023980792,0.0012564761,0.00038576938,0.0010812465,-0.00016112912,-0.00050874376,-0.0031008922,0.0018419908,0.00086828085,0.00041280486,-0.00078457116,-0.0040572886,-0.000780716,0.0023290471,0.0011636316,-0.00089570353,-0.0022218877,-0.0022669411,-0.00064863495,-3.4643935e-05,-0.00069512598,-0.002867499,-0.0015471593,0.0007199402,0.0012692096,0.00028641068,-0.002021698,0.00071588817,2.4085655e-05,-0.0014716615,-0.00027212595,0.00011037117,-0.0025787181,0.00039373646,0.00035020323,-0.00088617416,0.00037285169,0.0015870402,-0.00012624211,0.00029685182,-0.0021829867,3.5059525e-05,0.0013344728,-0.0045135844,-6.8936698e-05,0.0022032676,0.0016541666,-0.0017924595,0.00050016211,-0.002526508,-0.0029657787,0.00028277561,0.0021045641,-0.0011898529,-0.00021410659,0.0001506978,-0.00443549,0.0014952306,-0.00078074261,-0.0021035059,-0.00069711711,-0.00012809164,-0.0034474537,0.0016909584,-0.00018536004,0.00074208706,0.00096870711,-0.00092430296,0.0013376277,-0.00031701964,0.0012545726,0.00074593515,-0.00053481322,-7.3715522e-05,0.00053405897,-0.0015775168,-0.0014032326,0.0057451154,0.00033420854,-0.0032009893,-0.00068474679,-0.0017268884,0.0008871086,0.00023109725,0.0040237701,-0.001922017,0.0011636316,-6.6275879e-05,-0.00070353606,-0.00028619396,0.0026733,0.00026150915,-0.00027620943,0.00019092967,0.00041904288,-0.00047274152,0.00092787929,0.0014234061,-0.0012469607,0.00050261148,0.0033152378,0.0018595647,0.001171961,-0.00076994697,0.0023098908,-0.0009446171,0.0011117141,-0.003996642,-0.00015565743,0.00017052792,0.0009383803,0.0041856292,2.5787521e-05,-0.00026603719,0.0025005209,0.00067090186,-0.00022710064,-0.00075736887,-0.00071873672,0.00016457216,0.00012545165,0.0016077252,-0.0021556225,-0.00088355566,0.0055732929,0.0011327913,-0.0014810406,-0.0029504506,-0.00045851824,0.0024028892,-0.0014274624,-0.00022587536,-0.0008472724,-0.0013334476,-0.0015685646,0.0024823396,0.0022202998,-0.00025408727,-0.0016081656,0.0015996475,0.00016782375,8.944469e-05,0.00062390202,0.00041962704,0.0026898189,-0.0011556762,-0.0048017826,-0.0019328822,-0.000505963,0.001459213,1.8710985e-05,0.0010490423,0.0020142118,0.0002320587,-0.00082062305,0.00035384188,-0.001789842,0.0012043763,-0.00015348224,-0.00064863495,0.00026150915,0.0013959663,0.0011981391,-2.0989988e-05,0.0051251905,-0.00042682698,-0.0014403234,0.0012816329,0.0018073366,-0.0016251803,-0.002112213,0.002286005,-0.0011933974,0.00080297648,-0.00078354495,0.0035862188,0.0032022576,0.0012177612,-0.0035076122,0.00023814925,0.0019936355,-0.0040299792,0.00081754588,7.7119725e-05,-0.0010091907,0.0025672566,0.0010256478,0.0022095225,-0.00047348655,0.0050419395,0.00034568896,0.0017205936,0.0011000904,0.00045543193,0.00037015647,0.005450153,0.0020926594,-0.0032999488,-0.0020792431,0.0061088531,-0.0038852042,0.00057776533,-0.00026043714,-0.0024290635,-0.00020164252,0.0011325359,-0.0012357273,0.00047757145,0.00054792393,-0.00043523838,-0.0022707946,-0.0031174655,0.0051596594,0.00015983112,-0.0010890604,-0.001608959,-0.00069923731,-0.00082967827,0.00017795324,-0.0015191095,-0.0028049358,-0.00067133584,-0.0014884939,-0.00030717991,0.0022198115,-0.001504852,0.001057409,0.0013345199,-0.0024886984,0.00030573125,0.00071323376,-0.00094860684,-3.4643935e-05,-0.00027620943,-0.0006561198,0.0014137681,0.003370155,-0.00042682698,0.0023170096,-0.00014777995,-0.0034099041,0.001594909,0.0040816995,0.0014758778,0.00053306951,-0.00088677806,-0.0046402184,-0.0074672593,0.0014742407,0.0023882579,0.0022994589,-0.0027763149,-0.00049267657,0.0010912777,0.00035573493,-0.004912609,0.0021046645,0.00034757732,-0.0014854841,0.00053711182,-0.0046502846,0.0030070491,-0.00017233056,0.00045067831,-0.0012303686,0.00019898521,-0.00096027521,0.0028643188,0.0027040173,0.0025643635,0.0015667409,0.0050050618,-0.00050421035,-0.00070164747,-0.0046502543,-0.0010262415,-0.0013787766,0.0019774576,0.0027078441,0.00024003823,0.0018560019,-0.00052735979,0.0014835147,-0.00014810862,0.0014622766,0.00090176985,-0.0022985879,0.00017660512,0.0019887654,0.0027744371,-0.00099968723,0.0033026268,0.0020677672,0.001872069,-0.00029332367,-0.00064140063,-4.6407385e-05,-0.00051263931,0.0012686318,0.00020104041,0.0007106953,-0.0012073192,0.003246189,-0.00056227024,-8.252833e-05,-0.00069512598,0.00019092967,-0.0042471522,-0.00041539469,-0.0023190382,-0.0014403234,-0.00014777995,0.0010290856,0.0041151277,-0.003160267,0.0024686984,0.0010939248,0.0020538025,0.0013938713,-0.002868164,-0.0016128347,0.00029316805,0.0044931523,0.00072929793,0.00085291528,0.0013571481,-0.0013880607,-0.0018056726,-0.00036073448,0.0023298402,0.0014996403,-0.003021153,-2.7198703e-05,-0.0017851484,-0.0016040256,-0.00083208429,-0.0015354183,-0.002193638,6.8667485e-05,0.0031114161,0.00056563692,0.00243751,-0.00052937529,-0.0011429397,-0.0011924365,0.0012986767,0.0037258514,0.0025373395,-0.00087392333,-0.00088760762,-0.0032778059,-8.1516185e-05,0.002419275,-0.0012480616,-0.0011726578,-0.0011048805,0.002980903,0.0026539227,-0.0010584992,-0.00012904633,0.0024203165,0.00089918761,0.0020281415,-0.0012720901,0.0020670911,0.0007544097,0.001927928,-0.0036618028,0.0018429787,0.001930942,-0.00020105483,-0.0024648605,0.00085317121,-0.0024416473,0.00130827,0.00018685556,-0.0011766632,0.00071025981,-0.002867499,0.00041904288,0.00097972715,-0.0033410372,-0.0039651657,0.0012816329,-0.0034099041,0.0041151277,0.0038649885,-0.0024518706,0.00032449449,-0.00010126388,-0.0012323467,-0.0016981703,-0.00068023038,-0.001020933,-3.6455999e-05,-0.0028832188,-0.000706187,-0.0014084476,0.00062561637,0.0015634782,0.0010193347,-0.0067161583,-0.0055334594,0.0066132007,0.0031664021,-0.00076216423,-0.0019179069,0.00086328981,-0.0033738384,-0.0018315939,-0.00029696546,-0.0015544687,-0.0052746843,0.0010754613,6.8282642e-05,-0.0028609218,-0.0018252962,-0.0024838284,0.00094881992,-0.0027677239,-0.0055084216,0.0011233638,0.00039592836,-0.0013483855,0.0017580445,-0.0045659611,0.00099960899,-0.0012497747,-0.0038119834,0.0048988191,0.0026659844,-0.0043934407,0.0024548652,0.00026865652,-0.00027828715,-0.00087508828,-0.00012964166,0.00051111612,0.0014150857,0.000119778,0.0017068875,0.00069012805,-0.0017075088,0.00082927508,-0.00011927325,0.00027126627,-0.00039842047,-0.00012645478,-0.0013209975,6.1358555e-05,-0.002909136,0.0012692096,0.0014234061,0.00083527132,-0.00029898807,-0.0017271874,-0.002112213,0.0014758778,0.0010939248,-0.00010126388,-0.00061100244,-0.0011212916,-0.00073872941,-0.00051328782,0.0012969798,-0.00010813547,0.0019367404,-0.00018319613,-0.0019162522,0.00051307459,0.0027091082,-0.0018277788,-6.0555471e-05,0.0027087508,0.00074912044,0.00072188898,-0.00017014456,0.0011023129,-0.00049438237,-7.8559853e-05,-0.00099172005,0.00059720673,-0.0018178711,0.00015238867,-0.00024209647,0.0015740483,-0.0017135448,-0.0014365003,-0.0022900067,0.00048833194,-0.0025352184,0.00065793025,0.0043731935,0.00096999257,3.5593299e-05,0.0002205079,-0.0011796025,-0.00037870189,0.0040316011,-0.0039292173,-0.0012182946,0.0046967345,-0.0012084699,-0.0010215669,-0.0025260542,0.0011275372,0.0016456885,-0.00030632454,-0.0024871025,-0.0014798684,-0.0037056786,-0.0012391125,-0.0025306868,0.00071621231,0.0018554681,-0.0021080494,0.002669931,-0.0017207204,-0.0027419787,0.0011612608,-0.00052450598,-0.0008032863,-0.0018083111,0.0029957074,0.00028641068,-0.0012469607,0.0028748831,-0.00078120922,-0.0032450252,0.002286005,0.00053306951,0.0020538025,-0.0012323467,-0.00041681235,-0.00042821617,-0.00051328782,-0.00012845974,0.0007125701,0.0040528822,0.0016182192,0.00133161,-0.00081332627,0.00070588323,-0.00095085872,-0.0021557701,-0.001061223,-0.0015249992,-0.00095930964,0.0016458446,-0.0027813348,0.0032753663,-0.00042799803,-0.00208923,0.0010971862,0.0013934168,-0.0019880785,-0.00032912337,-0.0014884987,-0.0027152807,0.001220665,0.0019441368,0.0015320118,0.00020816087,-0.0013746095,-0.00034315672,0.004073841,-0.0044382569,-0.0010750372,-0.00042670531,0.002397797,0.0009035256,0.00080859417,0.00097134111,-0.00065188227,0.00048977404,-8.5417318e-05,0.002555533,0.0014198702,-0.0018209137,-0.0013886796,0.0023683429,0.002019505,0.00010299115,-0.0015179959,0.0016582328,0.0012473087,-0.00011646567,-0.0014851842,-0.00098501684,-0.003100918,0.0012069606,-0.00049438713,-0.0032874669,0.0013366195,-0.00073979281,-0.0015129973,-0.0022507615,-0.002021698,0.00050261148,0.0012462735,-0.0034774631,0.0010049663,-0.0011933974,-0.00088677806,0.0013938713,-0.0016981703,-0.0021366314,0.00061585411,0.0012969798,0.0007125701,0.002354816,-0.0032139639,0.0018641163,-0.0011777868,0.0035534412,-0.0010681994,-0.0034754482,-0.00029870904,-0.00075225079,0.0024262075,0.0017495707,-0.0046526214,-0.0037037722,0.0019885198,-0.0020689628,0.0029062862,-0.0024915931,0.0029763798,-0.00047375458,0.0010064103,0.0024110475,-0.0017231661,0.00017846683,0.00072608513,0.0042221478,-0.0063406017,0.00053213885,-0.00012329768,0.0015531198,0.0013239758,0.0057437914,-0.0061374122,0.0028177892,0.0024984747,0.0035412913,-0.006553517,-5.9097901e-06,-0.0044325095,0.00061775576,0.0031325166,0.00047616156,-0.00019503323,0.0014109609,0.0010859967,0.0015247804,-7.0420231e-05,0.00026401263,-0.0041396891,-0.0023909127,0.00026004155,0.0010035976,0.0038343692,0.00015903307,0.0060708913,0.00029594491,0.0042021565,-0.0027473841,-0.0015900863,0.0031257311,0.001768353,-0.0014716615,0.001171961,0.0013040731,0.0014571408,-0.0010330561,0.0035862188,0.0014742407,0.00029316805,-3.6455999e-05,-0.00026837897,0.0018768198,-0.00018319613,0.00133161,-0.0011777868,0.0011947598,0.0037311139,0.00042755371,0.0028833042,-0.00045793039,0.0053872646,-0.0011449003,-0.0030528875,-0.0015499748,0.00096877587,-0.00060835625,-0.0014031178,0.00095090539,0.001533549,0.00023955951,0.00049459698,0.0036314745,-0.001262281,-0.0007835208,-0.0019851536,0.0005749954,0.0018437066,-0.00088795988,-0.0011993917,0.00052667169,0.002653362,-0.00096303099,-0.0055281238,-0.0016519444,0.0021215548,-0.0033334383,-0.00047538722,0.0042214242,-0.0022279163,8.0220582e-05,0.0026179999,0.0021448584,0.0018733764,-0.003433336,0.00067638916,0.0014154755,0.0013500414,6.7039962e-07,0.0031137916,0.0029484758,-0.0033457605,0.00039385897,9.3459353e-05,-0.0021036052,0.00124692,0.00023025896,-0.00031134391,-0.0023500329,0.0019650509,0.00056432164,-0.00031605181,-0.0021999447,0.00070419767,-0.0037595128,0.00011037117,0.0023098908,-0.0025675473,0.0015493628,0.0016351068,0.0012177612,0.0022994589,0.00072929793,-0.000706187,0.00084181251,-0.002421135,0.00051307459,0.00070588323,-0.0010681994,-0.0010375407,-0.0020744099,-0.00045793039,-0.0017581317,0.0027285271,0.0032222728,0.00078547925,-3.1285253e-05,-0.00074036429,-0.0014873415,0.005162256,-0.00058899114,-0.0026118822,0.00076565636,-0.00013740606,0.0026335002,0.0013515935,-5.8842372e-05,0.00069521714,0.0020863628,-0.0012377188,-0.0011034907,0.00044132359,0.0023026611,0.0015394923,-0.0017807052,0.00072778387,-0.0017356956,-0.0021253248,-0.00052353338,0.0026447597,-0.0010017917,-0.0010707823,-0.0042248258,0.0036893431,-0.00068679979,0.0051560285,0.00030160548,0.0021923844,0.00227286,-0.003539131,0.0010812979,0.00022662509,-0.00037129614,0.0012935423,0.0010616379,-0.003671754,-0.0011023131,-0.0001313191,-0.00060732739,-0.0033306001,-0.0012112555,0.00073672669,0.0023864605,0.00051984357,0.0010062326,0.00093504462,0.0006092561,-0.0037507229,0.0013344728,0.00067090186,-0.00060834511,0.0029539486,-0.0013137169,-0.00047348655,0.0030070491,-0.0016040256,0.00086328981,-0.0016227423,0.00033670462,-0.00099172005,0.0010971862,-0.0024915931,0.0011781648,-0.0002794358,0.00049459698,0.002205852,0.0026335002,-0.00015676091,0.0019298066,0.0047776631,-0.0050588581,-0.0013216569,0.001548354,0.00092343514,0.00097561397,0.0031197764,-1.0051174e-05,-0.00087269831,0.0013801279,-0.0014540355,0.0030025814,-0.0034665559,0.0054188475,-0.0001512263,0.001914295,0.0041762066,0.00041110527,-0.0010001016,0.007335252,0.00070284524,-0.0023345519,-0.0015230039,0.0018695044,-0.0033141272,0.0035135813,0.0039797722,-0.0021010626,0.0021129963,-0.0031622323,0.0011397841,-0.0017065115,0.0016852593,-3.2678169e-05,0.00010391417,2.7150492e-05,-0.0023610642,0.0010098531,-0.00088808828,-0.0017330682,-0.0015852321,-0.0019713741,-0.00013052579,0.0016961558,0.00032311328,-0.0024347565,0.00040194605,0.0012389609,0.0018147512,-0.00054187881,0.00069463799,0.00078260682,-6.8936698e-05,-0.00075736887,-0.0021885925,-0.002428988,-0.0012760642,0.00034568896,0.00045067831,-0.0015354183,-0.0018315939,0.00084474982,-0.003921927,-0.0018178711,-0.0019880785,-0.00047375458,-0.0031906478,-0.00045005208,-0.001262281,-0.00089512893,-5.8842372e-05,0.00064712303,-0.00035114159,-0.00045421544,0.003669601,-0.00028047118,0.0015922023,0.0010911144,0.0006800503,-0.001791621,-0.0037086707,-0.0014540355,0.0039599793,0.00026678196,0.00074524504,0.010534369,0.002514106,-0.0016326991,0.0016273189,0.0022077318,0.00068060117,0.00090166877,-0.0013486349,-0.0044552564,-0.0029796273,-0.00043423049,-0.0037156721,0.00043523131,0.0012889405,-0.0027448276,-0.0035964741,-0.0039725797,0.007427497,0.0039688524,3.6716182e-05,0.0099291477,0.00027435104,0.0020906743,-0.0027680353,-0.0039660981,-0.00022287999,-0.001707132,-6.3317241e-05,-0.00046897745,5.2828906e-05,0.0019550707,-0.00086476251,0.00085477879,-0.00025617655,0.00033803889,0.00023648965,0.0023146153,0.000209024,0.0004749731,0.0014286286,0.0022032676,-0.00071873672,0.00097968322,-0.0056252027,0.0012329848,0.0017205936,-0.0012303686,-0.002193638,-0.00029696546,9.7808429e-05,-0.0047384833,0.00015238867,-0.00032912337,0.0010064103,0.00091082132,-0.0016131468,-0.0007835208,-0.00099096156,0.00069521714,-0.0026657449,2.2638868e-05,0.004692654,-0.0012579385,-0.00094231489,-0.00039669791,0.0026705834,0.003189769,-0.0032310517,0.00063473715,0.0030025814,-0.0031764289,0.00074524504,0.006445701,0.0058165884,-0.00066340862,0.0014408598,0.001295642,9.8011197e-05,0.0061561629,0.004942783,-0.00077001946,9.2618378e-05,-0.0097588939,0.0011588788,-0.00090860823,0.0022580648,-0.0020411264,0.0046811881,0.0038053432,-0.0035366393,-0.0059722738,0.0024250118,0.0031907785,-0.0012661264,0.0049245948,0.0018070364,-0.00072834475,0.0022300478,0.0018765111,-0.00029950922,-0.0006128774,-0.0012861779,-4.2307224e-05,0.0010306041,0.00014878197,0.0021380804,0.0032278972,-0.00023546819,-0.00017601442,-0.0017138541,3.7653676e-05,0.00091627149,-0.0007110227,0.00050016211,0.0016077252,-0.0010488145,0.0023231784,-0.0011776466,0.00037015647,0.0028643188,0.00056563692,0.0010754613,0.0010650469,0.00051209565,-0.0017135448,0.001220665,0.00017846683,0.0013308832,-0.00089949059,0.0018437066,0.00060629,-0.0011034907,0.00082738847,-0.0021664035,-0.0017342383,0.0019746309,0.0017504706,-9.5682736e-05,2.1320786e-05,-0.0014776114,0.0019923312,0.00073169303,-0.0001512263,0.0014141355,-0.0016326991,0.0014408598,0.00075719414,0.0011097732,-0.0042781888,0.0054475899,-0.00026674906,0.00150182,-0.0028331229,0.0032360086,0.0013613606,0.000475669,-0.0045835525,-0.003197903,-0.00053008429,-0.0040239233,0.0016814281,-0.0054689117,0.00015438754,0.0049700077,0.0019237673,0.00053846588,-0.0001202231,0.0013787783,0.00050336169,-0.00062326086,0.0005511112,0.0019832504,0.00018396919,-0.0024292755,-0.00030205474,0.0019504402,0.0011374122,0.0017451708,-0.0016929762,0.00087385928,0.0010513814,0.0017137586,-0.0012777795,-0.00084911349,0.0030543597,0.00021554328,-0.0011898529,-0.0014810406,0.00014178597,-0.0027580414,-6.8798745e-05,0.0061088531,-0.00050421035,0.0012986767,0.00094881992,0.0024784301,0.0013918616,0.00065793025,-0.00034315672,-0.00012329768,0.00020952487,0.0026155651,-0.00096303099,0.00040156894,0.00072778387,0.0045869204,-0.0017780398,-0.0013279427,-0.0029406629,5.2784686e-05,0.00050243589,-0.0023626549,0.00078224647,-0.0027648849,0.001336104,0.007335252,0.00028076726,-0.0013486349,-0.00077001946,0.00094952936,-0.00013629023,0.0032360086,-0.0064534127,0.0034242958,-0.00043151388,-0.001394472,0.00011250243,-0.0023808634,-0.0062229997,0.0013393128,-0.0018716571,-0.0034634236,0.0054944279,0.0042860936,-0.0021120585,0.0020608253,0.00071038965,-0.0033919596,5.1463136e-05,0.0030505473,0.00041818095,0.0017230253,0.0034197512,0.0034886121,0.001020246,-0.010059489,-0.0025499884,-0.0033297988,-2.44932e-05,-0.0018575999,-0.00042289977,-0.00082631766,0.00010500633,0.00080551922,0.0020843096,-0.00024348338,-0.0015255925,0.0035667748,-0.0018789948,0.00096870711,0.0015996475,-0.0013110704,-0.00067963427,0.0023747314,0.0051596594,0.00090176985,-0.0010584992,-0.0043934407,-0.00056527266,-0.010251563,-0.0025260542,0.0014198702,0.00047616156,-0.0031374775,-0.0058277691,0.00067638916,-0.0040263525,0.00227286,0.0013783772,0.00034717864,0.00056116438,-0.0012462696,-0.002598638,0.0015635518,0.00037593351,-0.001426729,-0.0014730882,0.00083561714,0.0016852593,0.0037877932,0.0099291477,-0.0012661264,0.0010032668,0.0052035509,-0.0001202231,0.0017783731,0.0066168761,0.0026255944,0.0025492496,0.0030505473,-0.0046416523,-0.011519813,0.0032283717,0.00052166233,-0.00069739666,-0.0087952694,-0.0010194477,0.0017149239,-0.0034567231,0.0038193834,-0.0030425927,0.0039708923,0.003965546,
0.069166934,-0.012727934,0.21408651,0.16374337,0.041901778,0.10416753,0.023151178,0.016335052,0.23393392,0.32294701,-0.27328543,0.017199561,0.020446072,-0.0542851,-0.035413856,0.0047785743,0.010861015,-0.0092264915,0.13569847,-0.38059174,0.14298638,0,0,0.26550188,0.072749802,-0.010211175,0.21973737,0.17256136,0.045354262,0.11224592,0.010000157,0.021078971,0.23974383,0.33676141,-0.27471539,0.019759406,0.019305087,-0.065841798,-0.066843668,0.003828711,0.011391638,-0.0097693544,0.13373151,-0.38011182,0.14174851,0.017922394,0.012938713,0.27995011,0.078563909,-0.0079382548,0.24100457,0.21142953,0.057687455,0.13803358,-0.031620739,0.031204648,0.26754982,0.38433016,-0.28481313,0.022013211,0.01990475,-0.10863215,-0.17299739,0.0022528719,0.011804079,-0.010200355,0.12698693,-0.37875585,0.13660254,0.081083539,0.063524688,0.33680274,3.1253007,3.1066323,4.7834857,3.2752619,4.1559811,4.7963281,3.0347211,3.4676482,3.2792522,3.370842,3.8320777,2.5452738,3.8235009,4.812753,2.4988527,5.8001602,5.673667,5.8370903,5.1045052,4.6620802,3.7473161,12.5,12.5,1.8593262,3.416003,4.685978,5.4355043,3.9278076,6.712603,5.5959374,3.2032415,4.9895748,3.6290074,3.7312371,4.6524316,2.7997979,5.466649,5.5589768,3.5059688,10.656329,9.8205171,10.124545,7.3782869,6.3824554,5.2718363,12.5,11.577116,2.1133989,4.57819,10.145649,6.326178,4.3549597,9.8545599,6.7074938,3.7494992,8.7168358,4.2112629,3.9195003,5.7190965,3.70763,9.4481319,5.7510697,3.3017692,12.5,12.5,12.5,11.232672,9.7233092,9.2744874,6.094496,5.0585971,2.3207084,-0.00072379129,-0.0035751266,0.0009232619,0.0014386082,1.6029957e-05,0.003441225,0.0029885263,0.0039706531,0.0013609426,0.0021332536,0.00016695693,-0.0018656703,0.0019290609,-0.0010953719,-0.009901954,0.0028619987,-0.0008538843,-0.0030984131,-0.0019465048,0.0019896337,-0.0011428062,0,0,0.0012003164,0.0011762884,-0.0021290195,0.0031242974,-0.0019338431,0.0039797844,-0.0014479011,0.0031622576,0.00027194966,-0.0023796821,-0.0017336182,-0.0015743252,-0.0028067163,0.002841486,0.0026169398,-0.0018939732,-0.0014329026,-0.0023338072,-0.0022235772,-0.0025616859,0.00053057525,-0.0035687474,7.2325475e-05,-0.0036244033,-0.0005721385,0.0015891602,0.00061961402,-0.00064076695,-0.00070012583,0.0022455003,-0.0016123571,-0.0010905022,-0.0019793442,0.0012038699,0.0018384257,0.0017169912,-0.0019270129,0.00093373861,0.0018971472,0.0008510325,0.001042236,-0.0024469269,-0.0039631793,-0.0016302544,0.00085978416,-0.00081432731,0.0012673498,0.001544237,0.0024336506,0.00059283033,-0.0035751266,0.0027627085,0.00087061454,-0.0018639504,0.0012231447,0.001591054,-0.0023114284,-0.0016911577,0.0010695886,-0.0032309038,-0.0017893982,0.002636199,-0.0015517324,-0.00040335128,2.1986554e-05,0.00078409198,0.00028438254,-0.00084352029,0.001671413,0.0014706481,-0.0011387912,0,0,0.0036173685,0.00034580428,-0.0018042455,0.00033188525,0.00088789336,0.00093349202,-0.00042305677,-0.0035108778,-0.0013322414,-0.0023370945,-0.0039863371,-0.00026453395,0.0012471563,-0.0032982025,-0.0014561294,-0.0001713191,0.0024528421,0.00098077654,-0.00095196518,0.0026710091,-7.3606128e-05,-0.0032323334,-0.0011091412,-0.0015290555,-0.0017064058,-0.0028237039,0.0043032375,-0.0014016083,0.00052078044,8.5090121e-05,0.00439373,-0.0016585525,0.00082681583,-9.1338714e-05,-1.0459241e-05,0.0015674804,-0.0012126598,-0.0027403981,0.00046700811,-0.0071213602,0.00047817505,0.00060827978,-0.0012204822,-0.00086567029,-0.0025311464,-0.0018143023,-0.0018357099,-0.00089115512,0.00090823725,-0.0017236586,0.0009232619,0.00087061454,0.00098482215,0.00015951797,-0.00034244431,-0.002560265,0.0020646884,-0.0031654002,-0.002110885,-0.0021184724,0.00018847594,-0.00033428724,-0.0067303889,0.003570185,0.0012589517,0.0020240253,0.0015063042,0.0011599135,0.00018017741,3.5260825e-05,0.0010937492,0,0,0.0003741958,0.0017150515,-0.0027013344,0.00064688333,0.00035754736,0.0003691303,0.0014323967,1.1713733e-05,0.00033056066,-0.0030548268,0.0023750773,0.0022137774,0.0024114045,-0.0041258425,-0.0027758257,-0.003744669,-0.002049588,-0.0024348756,0.0011015278,-0.0015552031,0.0014251607,-0.00093047164,0.00032503763,-0.00089676835,0.0028145528,0.001738536,0.00054598532,0.0012709844,0.00037528919,0.003649983,-0.0017656177,0.002044108,0.0029876584,-0.0025563406,-0.001384054,0.00062352347,-0.0019003615,0.0021072886,-0.0013397013,-9.0564999e-05,0.0023693211,0.0016916659,3.2001236e-05,-0.0024369383,0.00095424616,-0.00063028665,-0.0024894975,-0.00028178011,0.00096796009,0.00081367853,1.6029957e-05,0.0012231447,-0.00034244431,0.001134673,-0.0015798029,-0.001042683,-0.00051248765,0.00068606639,-0.004013415,0.00063296634,-8.8122529e-05,-0.00072062085,0.0027179419,-0.0019390652,-0.00026869685,-0.0019374647,0.0029514732,0.0023665636,-0.00090869291,0.00050303397,-0.00099957127,0,0,-0.00056112088,0.00024994591,-0.0002122541,-0.0018668086,0.0016790547,-0.00047894963,-0.00015455257,-0.00088959621,0.00082323163,0.0021242443,-0.00073044419,-0.0019106333,-0.0010185845,-0.0020198562,0.00098416924,0.0043373957,0.0011816942,-0.0017653896,-0.00031339054,-0.0005647335,-0.0017441417,0.0018268179,-0.00020572256,-0.00075673469,0.0011841556,0.00096494084,-0.00027545589,0.00039054057,-0.0027816424,-0.00071139792,0.0024518676,-0.00019458529,0.0031698397,0.0015387747,0.0016609273,0.0017167597,-0.0024103627,-0.00011886231,0.0029867554,-0.0038762442,0.0001285621,0.00097722238,-0.0041982021,0.0045364274,-0.00054174347,-0.001300064,-0.00079086555,0.0016730013,-0.0027309821,-0.0010628719,0.0029885263,-0.0023114284,0.0020646884,-9.0282339e-05,-0.00051248765,-0.00052843012,0.0025567507,0.0032102751,0.0017157614,-0.0001111119,0.0014214677,-0.0044270053,-0.0024480701,0.0010688792,-0.0055777084,0.00046505995,0.00058822433,-0.0035192782,0.00045812854,0.0028713381,-0.0022694916,0,0,-0.0026766736,4.6872541e-05,-0.00037071565,0.0032055045,0.0024827982,0.0044578384,0.0038606875,0.00080588288,-0.0025027483,0.0023484237,0.0042322124,0.0054007982,-0.0038104516,-0.0018818563,0.00032792927,0.0017778918,-0.0033044811,0.0018586859,-0.0046999418,-0.0016057697,0.0021910337,-0.00043477127,-0.00036252342,-0.0013261219,0.0015618908,0.0031674632,-0.0042403999,0.0012697468,0.001750512,0.0038576762,-0.0029328727,0.00051023508,-0.00071130516,-0.0047558477,-0.0048206195,-0.00043741091,-0.00038563539,0.0066714765,0.0039349709,0.0036378675,0.0017503384,0.0018175351,-0.00020378229,-0.005687872,0.0040498341,-0.0032153029,-0.0037377924,-0.0023155296,0.00022711451,-0.0019640504,0.0039706531,-0.0016911577,-0.0031654002,-0.00026478213,0.00068606639,-0.0040917223,0.0032102751,0.0052365099,-0.00068268982,0.0025552131,0.00034941779,-0.0032973988,0.0045128545,0.0012216127,-0.0063899143,0.00025633868,-0.00031492746,-0.00017383851,-0.0016131612,0.0011898816,0.0014624924,0,0,-0.00060444213,0.0026069868,0.0012054512,0.0021946192,0.0016971287,-1.0169335e-05,-0.00052410577,0.0022865398,-0.0031566197,-0.0047386349,-0.0030748645,-0.0011441995,-0.0022333815,-0.00012321297,-0.0014109134,0.0065295945,-0.0032530777,0.0019310267,0.0036383425,-0.0016913282,0.0044217832,-0.0039083889,-0.0026395745,0.00089597953,0.0060655466,0.0020435458,-0.00056192197,0.00061470191,0.0032126788,0.0012254949,-0.00014892806,0.0018762006,0.0057361294,0.0021646949,-0.0027933223,0.0013439904,0.0010164464,-0.00355856,-0.0072224514,0.0029126115,0.00083608749,0.00025133738,-0.0014123199,-0.00031513697,0.0015339746,0.00049605499,-0.0028578936,-0.0031921511,-0.00091829208,-0.0031138155,0.0021332536,-0.0032309038,-0.0021184724,0.0012467098,0.00063296634,0.0014707521,-0.0001111119,0.0025552131,-0.00112331,0.002909259,0.00091231747,-0.00046672993,-0.0031029506,0.0019546372,0.00027316083,0.0013452111,0.0021804891,0.00011542701,-0.00017270134,-0.0026478614,-0.00032761316,0,0,-0.00083749765,-0.00080969392,0.00021318202,-0.00065525768,0.002595743,-0.0017789942,0.0021174503,0.0013931924,0.00058048854,0.00029535554,0.0022207936,-0.0028925097,0.00075472046,-0.001418985,0.00085745395,-0.00094776345,-0.00026814536,-0.002475277,0.0013625615,-0.0015218972,-0.00085573431,0.0030929429,0.0010992486,-0.00075833333,0.00097570613,0.00044916344,-0.0010666941,0.00073291419,0.001346984,-0.0018132722,-0.003817863,-0.00080191168,-0.003901157,0.00094658939,-0.0046611472,0.00042882485,0.0004621083,0.0034866087,0.0010914255,0.0027681355,0.002144253,-7.1288997e-05,-0.0029082352,-0.0026685049,0.003155651,-0.0031518928,0.00076797391,0.0011402911,-0.0021916376,0.00050074911,-0.0018656703,0.002636199,-0.00033428724,0.00013649179,-0.00072062085,0.0041738442,-0.0044270053,-0.0032973988,-0.0007389862,-0.00046672993,0.0012119183,0.0044763232,-0.0024001816,-0.00020653082,0.0033400418,-0.0018211745,0.00070320786,0.0021254971,0.0044771804,-9.3548162e-05,0.001265666,0,0,-0.002146029,0.0014587085,-0.002458035,-0.0019985794,-0.0022714126,0.0043723681,-0.00070968107,-0.0024190291,0.0029315181,-0.0019340897,-0.0050208934,-0.0018788792,0.00097734635,0.00028767007,-0.0014555611,-0.00088526533,-0.002908429,0.001734641,-0.0028096992,0.0078019129,-0.0038798891,0.0023276258,0.00060529937,-0.0017894875,-0.0010397972,-0.00015606352,0.0059044806,-0.0026808473,-0.0020519571,0.0029419747,-0.00041949899,-0.0046622519,0.0026585945,-0.00028136897,-0.00022825466,-0.00088834209,-0.00015493041,-0.0041526879,-0.0031230481,-0.00153411,-0.0022975141,-0.0031135512,-0.0021926941,0.0030174148,0.0010062234,0.0051611031,-0.0011987061,0.0042925072,0.00037216977,-0.0065523765,-0.0010953719,-0.00040335128,0.003570185,-0.0033563094,-0.0019390652,-0.00036748662,0.0010688792,0.0012216127,0.0024034137,0.0019546372,0.00016413257,-0.00020653082,-0.004452706,0.00015800591,0.0037507747,-0.00029948026,0.0034621621,0.00056247575,-0.0015973528,0.00057697711,-0.00064658061,0,0,0.001573113,0.00022598808,-0.00051116238,-0.00078705567,-0.000926351,-0.0021625759,0.00029206014,-0.0010781546,-0.00021983701,9.6270878e-05,-0.0010111729,-0.0017322318,-0.00072945023,0.00096195625,-0.0020489252,-0.003124274,0.0004752379,0.00012697287,0.00079023451,0.0052572978,-0.00036449408,-0.0018262586,0.0050374007,-0.0013839468,-0.0029918148,-0.0023221806,0.0034084686,-0.0030977295,0.0033268149,-0.00048486702,0.0048380818,-0.00044177479,0.0034276557,-0.00062036701,0.00023050097,0.003083692,0.0027806244,0.0026085193,0.0029928916,8.7257852e-05,0.0026941569,-0.00061308119,0.0036388244,-0.00059583085,-0.0019008817,0.00018213421,-0.00044222374,0.00034671606,-0.0014048097,-0.00038656455,-0.0019465048,0.001671413,0.00018017741,0.002072832,-0.00090869291,-0.00078045304,0.00045812854,-0.0016131612,0.0011026352,-0.00017270134,0.00013544758,0.0044771804,-4.1210422e-06,-0.0015973528,0.0053639876,-0.0030482791,0.00050730776,0.0054493219,-0.002123353,-0.00065693731,7.3871274e-05,0,0,0.0033865195,-0.0012553014,-0.0005053401,-5.3671185e-05,-0.0018685312,-0.0031828398,-0.0028477713,-0.0013467483,-0.00019882469,-0.0020888207,0.00089777761,-0.0008344226,-0.00055667092,-0.00033374906,-0.00058582056,-0.0017835403,0.0030339581,-0.00061498087,-0.0053298131,0.00026602518,-0.0018188382,0.00045030775,-0.0019533597,0.00066554247,-0.0044561733,-0.0010965547,-0.00448977,0.00065021296,-0.0025363468,0.00048819894,0.0022670317,-0.0013668668,0.0043381987,0.0014995274,0.0024817089,-0.0014390445,-0.0011795157,-0.0012516945,-0.00025414421,-0.0040893902,0.00025536301,-8.8201303e-05,0.0011211726,0.0048411937,0.0039962562,0.00079764188,0.00010061198,0.00094130893,0.00051790173,-0.0012177359,0.0019896337,0.0014706481,3.5260825e-05,0.0023112999,0.00050303397,-0.00027767913,0.0028713381,0.0011898816,-0.0036675991,-0.0026478614,-0.00061883111,-9.3548162e-05,-0.0010213707,0.00057697711,-0.00038838757,0.0019743203,-0.0028052952,-0.0026890416,-0.00065693731,0.00061949387,-0.0010250879,0,0,0.0011902389,0.00085583886,-0.0012531353,0.0013588729,-0.0019821811,0.0024148954,0.0020419203,-0.0015990704,-0.003984249,-0.00022043208,0.00087119566,-0.0014078947,0.0007597437,0.0013194432,0.00021095875,-0.0017722355,-0.0027236182,-0.0012148305,-0.0009121617,0.00076822928,-0.00020629934,-0.00095902857,0.0022841528,-0.0022459695,0.0044233668,2.7819465e-05,-0.0053997074,0.00084048043,0.0007593252,-0.0029183187,0.00067671793,-0.00074839945,-0.00081570152,-0.00075436762,-0.00071467711,-0.0016608644,-0.00087509961,7.9751419e-05,0.0019990273,-0.0022518567,0.001009715,0.0017737085,0.0025148332,-0.0034350549,0.00098154817,0.00035266106,-0.0022269148,3.5148774e-05,0.00012102587,0.00015404909,-0.0011428062,-0.0011387912,0.0010937492,-0.0011483839,-0.00099957127,-0.0043978976,-0.0022694916,0.0014624924,0.0023357478,-0.00032761316,0.0037819757,0.001265666,-0.00033057586,-0.00064658061,-0.00027092408,-0.002303152,-0.0012433394,-0.00031075575,7.3871274e-05,-0.0010250879,0.0015382806,0,0,-0.0036798865,-0.0013858313,0.0015320407,0.00095253504,-0.0033009571,0.0013035334,-0.0012677646,0.0015333337,-0.0011544876,0.00051392195,0.00033482264,-0.0040777298,0.00016343159,-0.0012706653,0.001004159,0.0017675597,0.0029878711,-0.0017673715,-0.0015563226,-0.00047216765,0.0013224774,-0.0018515853,-0.0029799976,-0.00040771066,0.0012345031,0.0013699695,-0.0006803767,0.00034183448,-0.00064972313,0.0012087362,0.0016772402,-0.0017513099,-0.0063135883,-0.0022768655,0.0020476301,0.00054341332,-0.00063168519,-0.0038611836,0.0026227024,-0.0056456053,0.0031188019,0.00043414963,-0.0024217228,0.0055879999,-0.00027150438,0.00074510968,0.0041810455,0.00023555544,0.0039858175,0.00084441546,0.0011762884,0.00034580428,0.0017150515,0.0030203404,0.00024994591,0.0009956297,4.6872541e-05,0.0026069868,0.0019309193,-0.00080969392,-0.0015768895,0.0014587085,-0.0024561257,0.00022598808,-0.0021976341,0.00172186,-0.00051477525,-0.0018720045,-0.0012553014,0.00085583886,-0.0013858313,0,0,0.00034157019,0.0032873944,-0.00085008769,0.0029420008,0.0011775491,0.0037359885,-0.0029147477,0.00027940711,-0.0024411256,-0.0023234549,-0.003257744,-0.0016539339,-0.00055753334,0.0030141167,0.0026018258,0.000849371,-0.002014039,0.00061092456,-0.0018010541,-0.0048353404,-0.0010692378,-0.0019325508,-0.00041446508,-0.0019595011,-0.00019942723,0.0020353989,0.002953649,-8.0532493e-05,0.0012053904,0.0037960107,-0.0025777579,-0.0018984207,-0.0066597257,-0.0003659952,9.9659495e-05,0.0017335345,-0.0015971224,0.0037609949,0.0006323811,0.0016700752,-0.00084111623,-0.0015276591,-0.0031110126,-0.0045963962,6.6977426e-05,0.00017098506,8.9416851e-05,0.0055646814,0.0010294891,0.00062849019,-0.0021290195,-0.0018042455,-0.0027013344,0.0027476976,-0.0002122541,0.0016499131,-0.00037071565,0.0012054512,0.0027638704,0.00021318202,-1.8379242e-05,-0.002458035,0.0015789021,-0.00051116238,0.00092802707,-0.0019450317,0.00091673784,0.0025036136,-0.0005053401,-0.0012531353,0.0015320407,0,0,-0.00086332842,-0.00085008769,0.0013416965,4.8834223e-05,-0.0030757105,-0.00042011571,0.0014775947,0.00043930233,0.0012526416,-0.00027465987,-0.0010903841,0.00049268228,-0.002182632,-0.00025279471,3.6437523e-06,0.0022038375,-0.00083161923,-0.0014346004,0.00065772224,0.0034721619,0.00062147577,-0.0033593459,0.0028145643,-0.00019295286,-0.0027807575,-0.0019857167,0.0086473634,-0.0024808688,-0.00062988163,-0.0039932803,0.0029055073,-0.0025633964,0.001940168,0.0059277652,0.0034878856,0.0011192793,-0.0002183362,0.0035501808,0.0013564437,0.00028530852,0.0025255806,-0.0017629831,-0.003112584,0.0012634289,-0.0020204477,-0.00063561402,-0.0021416148,-0.00022652774,0.0049434439,0.0015990737,0.0031242974,0.00033188525,0.00064688333,-0.0029602509,-0.0018668086,-0.0010297174,0.0032055045,0.0021946192,0.0053274569,-0.00065525768,-0.0011774936,-0.0019985794,0.0038276799,-0.00078705567,-0.0065162657,0.00026650898,0.00033650478,-0.0013661977,-5.3671185e-05,0.0013588729,0.00095253504,0,0,-0.0014187296,0.0029420008,4.8834223e-05,0.0023662615,-0.0012225941,-0.00041282348,0.0028703928,0.00034012795,-0.0013550218,0.00039011132,-0.00036104187,0.00082623748,0.0012249247,-0.0011141968,-0.0021236512,-0.00050389184,-0.0022087894,-0.003879048,-0.0025863611,-0.0024321075,0.0012201182,0.0016918198,-0.0017644187,0.0008462163,0.0015603644,0.0024104552,0.0041655716,0.001906503,0.0014882389,0.00062919053,-0.00048003549,0.0013134819,0.0020249918,-0.00053434531,-0.0021240601,-0.0021239413,-0.00031834349,0.0047111048,-0.00023139159,0.0034032953,0.0038721669,0.00056883114,-0.0029893321,-0.0014657521,0.00051456298,-0.0005477856,-0.0041141968,-0.0017355984,0.00010843573,0.0010307985,-0.0019338431,0.00088789336,0.00035754736,0.00058207036,0.0016790547,0.00017875174,0.0024827982,0.0016971287,-0.0040003152,0.002595743,-0.00081661397,-0.0022714126,0.0016183819,-0.000926351,-0.0010602613,0.00057693822,-0.0014133466,-0.0015886751,-0.0018685312,-0.0019821811,-0.0033009571,0,0,-0.0040672048,0.0011775491,-0.0030757105,-0.0012225941,0.0014726712,0.00019424882,-0.00084448593,-0.002585167,8.5231724e-06,0.0023314943,0.0029230343,-0.0011787942,0.0022811177,0.0014791413,-0.0030837437,-0.001728258,0.0023030148,-0.0023229576,0.0017238888,0.0043067235,-0.0022897554,-0.00028393389,-0.003883746,0.0020023903,-0.0013674549,-0.00072362791,0.0011133191,-0.0013981451,0.0010786208,-0.00024645771,-0.0032799273,0.00093595145,-0.0046420681,0.003696754,-0.00053147151,0.004871228,-0.0030309581,-0.00053318163,0.0045255803,0.0015029918,0.0011831508,0.0053660165,-0.0010341296,0.0011722796,-0.00011487034,-0.0011713416,0.0013753028,-0.0016753428,0.00070368073,0.0010055247,0.0031622576,-0.0035108778,1.1713733e-05,-0.0044039823,-0.00088959621,0.0012783868,0.00080588288,0.0022865398,-0.0015748792,0.0013931924,-0.0032079741,-0.0024190291,-0.00056595063,-0.0010781546,-0.0035295067,6.5280723e-05,-0.00083679013,-0.00031253191,-0.0013467483,-0.0015990704,0.0015333337,0,0,0.00014046655,0.00027940711,0.00043930233,0.00034012795,-0.002585167,-0.00024252309,0.0033935183,-0.0010513228,-0.0023501357,-0.0004072886,0.0035854471,-0.0011799504,-0.0014849584,-0.0039131141,-0.0018297646,5.9878554e-05,-0.0022064024,-0.0034699406,-0.00045357518,0.0040860417,-0.00032462258,0.0020054607,0.0021991734,0.0006189177,-0.0019698972,0.0017294096,-0.0022232046,-0.0014349857,-0.001990847,-0.0046920935,-0.0027848004,-0.00061916954,0.00015716676,-0.004647289,-0.003861677,-0.0042957223,0.00024894097,0.0018544662,0.0019474072,-0.00080746761,0.00067103075,0.0015818178,0.00028896242,-0.00098802653,0.0030432539,-0.00074984628,0.0011621478,-0.0023629927,-0.0029809594,-0.0025878778,0.00027194966,-0.0013322414,0.00033056066,-0.0017673894,0.00082323163,0.0058178501,-0.0025027483,-0.0031566197,0.0075199292,0.00058048854,-0.00099363043,0.0029315181,0.00035497156,-0.00021983701,0.0011574081,0.0019613164,0.0011450058,-0.0010333766,-0.00019882469,-0.003984249,-0.0011544876,0,0,-0.0055201192,-0.0024411256,0.0012526416,-0.0013550218,8.5231724e-06,-0.0037283115,-0.0019505572,-0.0023501357,-0.0088961063,-0.00093282552,0.001805866,0.00011901561,0.0023482772,0.00062115999,0.0020998856,-0.0030017466,6.017367e-05,-0.0027989623,0.0032968124,-0.001534582,0.0019662941,0.00020652208,0.0014517324,0.001318642,2.8391292e-05,-0.0042728181,-0.0032281091,-0.0021630501,0.0033881556,-0.0024761134,-0.0041004435,-0.001006836,0.0044316483,-0.0014779367,0.00372391,-0.00083771995,2.7859786e-05,-0.0048408319,-0.0052735639,-0.0022406477,-0.00063019725,0.0018650003,0.00041378707,-0.00021864454,-0.0060664024,0.0054687086,0.0020334247,-0.00047522513,-0.00087173756,5.2005012e-05,-0.0023796821,-0.0023370945,-0.0030548268,-0.00028063114,0.0021242443,0.0032412357,0.0023484237,-0.0047386349,0.0026364316,0.00029535554,0.0020589115,-0.0019340897,0.0026064913,9.6270878e-05,-0.0057359627,-0.0019604219,0.00069490867,0.0017459177,-0.0020888207,-0.00022043208,0.00051392195,0,0,-0.001471536,-0.0023234549,-0.00027465987,0.00039011132,0.0023314943,-0.0024782606,8.8331622e-05,-0.0004072886,-0.00093282552,0.0014617899,0.0049074668,-0.000270947,-0.0012783045,-0.00077417624,0.0018102238,0.00021012844,-0.0014498607,0.002387812,0.0018145794,0.004641713,-0.00066401381,-0.0013864734,-0.00015482773,0.0022967591,0.0070325588,-0.0034604423,0.00087408621,-0.0022701294,-0.00052852668,-0.0056546142,-0.009124426,-0.0041230056,0.0011147459,0.0023182436,0.0022708438,0.0050776986,0.00034108838,0.00082062012,0.00041345479,0.0048180705,-0.0018160472,-0.00026826899,-0.0070116507,0.0051246099,-0.00054667585,-0.0023536165,-0.0051553225,-0.0067485518,-0.00058368858,0.00029587154,-0.0028067163,0.0012471563,0.0024114045,0.0018550322,-0.0010185845,0.0022139986,-0.0038104516,-0.0022333815,-0.0016375513,0.00075472046,0.0014124114,0.00097734635,-0.00083034361,-0.00072945023,-0.00040591694,0.0011322304,-0.0022543745,0.0030864044,-0.00055667092,0.0007597437,0.00016343159,0,0,-0.0039236084,-0.00055753334,-0.002182632,0.0012249247,0.0022811177,0.0059122074,0.001202125,-0.0014849584,0.0023482772,-0.0012783045,-0.0021425732,0.0010309087,-0.0017492814,0.0011358537,-0.0026303655,0.0016979891,0.0016150046,0.0019208764,-0.00049054214,0.0007189595,0.00030624456,-0.0015666119,-0.00097229546,-0.0024881781,0.00077033229,-0.0010393558,0.0037995564,1.3199169e-05,0.0019111993,0.0071492175,0.00044811214,-0.0037545158,0.0025907575,-0.0015059633,-0.00011770317,0.0027463782,-0.0010233997,0.00038271559,-0.0030294624,0.0021411474,0.0010620899,-0.0045149269,0.00029111662,-0.00017151027,0.0022343431,0.00047567835,-0.0038518458,0.0016101283,-0.00026012439,-0.0042604083,0.0026169398,-0.0014561294,-0.0027758257,0.004359964,0.00098416924,-0.0034473624,0.00032792927,-0.0014109134,-0.0015976063,0.00085745395,0.0033926233,-0.0014555611,0.0041567068,-0.0020489252,-0.00018442404,-7.6420765e-05,-0.00038149289,7.7274318e-05,-0.00058582056,0.00021095875,0.001004159,0,0,0.00093920864,0.0026018258,3.6437523e-06,-0.0021236512,-0.0030837437,-0.00040267379,0.002817431,-0.0018297646,0.0020998856,0.0018102238,0.0012519415,0.00040491849,-0.0026303655,-0.0015211777,0.00023933135,0.0047778148,-0.003288131,0.0011461411,-0.0007065244,0.0036302162,-0.00051556024,-0.0010645023,-0.0033789845,0.0044357639,-0.0014240314,-0.00043198964,0.0032742928,-0.00064953759,5.8166375e-05,-0.00095446643,0.0063964876,-0.0010775806,-0.00066127326,0.0018161579,0.0021536422,0.0029685949,0.00030434405,-0.0021900819,0.0017831727,0.0061304362,0.0026237774,0.0022453251,0.0019583707,0.00012617315,-0.001846261,0.0004958952,0.0045697389,-0.00036348014,-0.00010859576,0.00017331377,0.0015891602,-0.0028237039,0.001738536,-0.0031454187,0.00096494084,0.0023013049,0.0031674632,0.0020435458,0.00016428194,0.00044916344,0.00042594166,-0.00015606352,0.00047202953,-0.0023221806,-0.0042607297,0.0028406284,-0.0016423025,0.00015955152,-0.0010965547,2.7819465e-05,0.0013699695,0,0,0.00266423,0.0020353989,-0.0019857167,0.0024104552,-0.00072362791,0.0002873376,0.00080636143,0.0017294096,-0.0042728181,-0.0034604423,-0.0011665046,-0.00023683016,-0.0010393558,-0.00027496372,-0.00043198964,-0.0040709475,-0.00079438154,0.00095063989,-0.00093755679,-0.00070294744,-0.0016849543,0.00020654255,0.00054937802,-0.0018255567,0.0022260101,-0.0014047004,0.0027747207,0.00018734618,0.0011798538,-0.004798084,-0.00070561157,0.00071493165,-0.0047077436,-0.0038330314,-0.00022931787,0.0015520561,-0.0027666117,-0.00066051562,-0.0016319255,-0.0012570929,-0.0024105276,0.0027021268,-0.0038438998,-0.0012951418,-0.00010245594,0.0019147058,0.0030150082,-0.0038128939,-0.0045043486,0.0012296039,-0.00064076695,-0.0014016083,0.0012709844,-0.00015521554,0.00039054057,-0.0020595243,0.0012697468,0.00061470191,0.0035869815,0.00073291419,0.0025317144,-0.0026808473,0.0038663255,-0.0030977295,0.0073388595,0.00025833104,0.0014591699,0.0019260145,0.00065021296,0.00084048043,0.00034183448,0,0,0.004769135,-8.0532493e-05,-0.0024808688,0.001906503,-0.0013981451,-0.0013969268,0.00055202848,-0.0014349857,-0.0021630501,-0.0022701294,0.00013234125,-0.00067279378,1.3199169e-05,-0.0037190952,-0.00064953759,0.0029580126,-0.00054683601,0.00066909064,0.0010070427,-0.0020790497,0.0019065451,0.0021815301,0.0068406445,0.0023878184,-0.00033441513,0.00018734618,-0.0037248677,-0.00027321551,0.0022418254,-0.0019097913,-0.0021291755,-0.00044031556,0.002340118,6.5414555e-05,-0.00033120892,-0.0039953418,-5.1429636e-05,-0.00034917651,-0.0035137003,-0.00015680237,0.0032387128,0.00081811109,-0.0008873601,0.0025801382,-0.0022754147,-0.00077608007,0.011511445,-0.0017660204,-0.0030166648,0.0029776269,-0.00070012583,0.00052078044,0.00037528919,0.0032356001,-0.0027816424,-0.0011601108,0.001750512,0.0032126788,-0.00042667546,0.001346984,0.00051879832,-0.0020519571,-9.8867675e-05,0.0033268149,0.00047389123,-0.0010019757,-0.00098602297,-0.00095601896,-0.0025363468,0.0007593252,-0.00064972313,0,0,0.0012617865,0.0012053904,-0.00062988163,0.0014882389,0.0010786208,0.0018686857,-0.0015460394,-0.001990847,0.0033881556,-0.00052852668,0.0037562086,-0.0028757766,0.0019111993,-0.002789507,5.8166375e-05,0.00045872988,-0.00095364321,-0.0021210723,-4.3088398e-05,-0.0014068458,0.00021803219,-1.7357508e-06,-0.0006782408,0.0019461859,0.00068798293,0.0011798538,0.00041700624,0.0022418254,-0.00018810509,0.001230714,-0.0035231395,0.00047216953,0.0017796304,0.002372687,0.00084613019,0.0013444442,0.00013292335,-0.00047971903,0.0017610944,0.0026524589,8.4772575e-05,0.0029418179,-0.0018677454,0.0017759205,-0.0003784969,-0.0034821748,0.003549931,-0.0038823575,0.0024622077,-0.00064107958,-0.0010905022,-0.0016585525,0.002044108,-0.00030482118,-0.00019458529,0.0018393318,0.00051023508,0.0018762006,-0.0049206072,-0.00080191168,0.00051289955,-0.0046622519,-0.00290745,-0.00044177479,0.00053629261,0.0032775078,-0.0012923073,0.0004968642,-0.0013668668,-0.00074839945,-0.0017513099,0,0,-0.0028794086,-0.0018984207,-0.0025633964,0.0013134819,0.00093595145,0.0014705593,0.0037107071,-0.00061916954,-0.001006836,-0.0041230056,0.0012980963,0.0015859685,-0.0037545158,-0.0018435201,-0.0010775806,0.0039653277,-0.0012512225,-0.0041303705,0.0017742208,0.0044655145,-0.0001521504,-0.00057754058,-0.0011773427,-0.0003297588,-0.0041397551,0.00071493165,-0.0058686526,-0.00044031556,0.00047216953,0.0012210587,0.00073956252,-0.0034214112,0.0014453673,-0.00089016195,-0.0010465218,-0.0029634922,-0.0020763261,-0.001570834,-0.0011367361,-0.0022696696,0.0020639886,0.00059299945,-0.00027530218,-0.0021634973,0.0018134319,0.00063968933,0.0058459135,0.0001939774,0.00024119919,-0.00040661698,-0.0019270129,-0.0012126598,-0.0019003615,-0.0032673561,-0.0024103627,-0.0018492279,-0.00038563539,0.0010164464,-0.00068483142,0.0004621083,-0.00069752452,-0.00015493041,-0.00047955777,0.0027806244,0.0051773359,-0.0022127866,-0.0010802261,-0.0010015125,-0.0011795157,-0.00087509961,-0.00063168519,0,0,0.00011416842,-0.0015971224,-0.0002183362,-0.00031834349,-0.0030309581,-0.0018669435,0.0027513935,0.00024894097,2.7859786e-05,0.00034108838,0.00031945211,-0.0035752766,-0.0010233997,-0.0041459722,0.00030434405,0.00028525861,0.0030905006,-0.0017336527,0.0024065442,0.0017998525,0.0017303789,-0.0044373711,0.0046400923,0.0022756075,-0.0012982513,-0.0027666117,0.0042177094,-5.1429636e-05,0.00013292335,-0.0040982316,0.0018522716,-0.0020763261,0.0042758091,-0.0013092447,0.0019035126,-0.0051357119,0.0014757922,0.00080006472,-0.0020183524,0.0010566281,-8.7600889e-05,-0.00068496831,0.00077728093,0.0045358626,0.0026820895,-0.0027167778,-0.0026046623,-0.0036208812,-0.0065414196,0.0001091066,0.00059283033,-0.0017236586,0.00081367853,0.0012285366,-0.0010628719,-0.0031252439,-0.0019640504,-0.0031138155,0.00019448309,0.00050074911,0.000484829,-0.0065523765,0.0039512966,-0.00038656455,0.0025982583,0.00021698001,0.0022219469,-0.00087280342,-0.0012177359,0.00015404909,0.00084441546,0,0,0.00095965052,0.00062849019,0.0015990737,0.0010307985,0.0010055247,0.00072027779,-0.004023238,-0.0025878778,5.2005012e-05,0.00029587154,0.00039322843,-0.0014551567,-0.0042604083,-0.0026151047,0.00017331377,0.0042159077,0.00059618343,0.00073597313,-0.00027420009,-0.0031782479,0.002859271,-0.00033999999,0.00079557153,-9.9764202e-05,0.0006066214,0.0012296039,-0.0013551272,0.0029776269,-0.00064107958,-0.0034904905,-0.0023034008,-0.00040661698,0.0035246937,0.0037337044,-0.00022570041,0.003104408,0.0001091066,0.0038009142,-0.0016256669,0.0076240892,0.0020772997,-0.0028138217,-0.00075247428,0.0063914038,-0.0027976964,-0.0030721261,0.00046569198,-0.0029320449,0.0037706765,-0.0047919856
};

/* Route B. The sole estimates schedule a feedback law for the stance and
 * swing legs. Authority is zero in the ordinary q09 envelope. */
/* Incremental vibration and attenuation proxy for sole compression.
 * Keep relative variation, not absolute motor state. At a 50 Hz update
 * rate d1 emphasizes body motion, d3 emphasizes fast contact response.
 * Pack 20 channels x 9 scalars within a[110..289]. */
#define VCHAN 20
#define VPAR 9
#define VN (VCHAN*VPAR)
static void vibration_b(double *a,const double *o,double *v) {
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double ext=l.down>r.down?l.down:r.down;
    double x[VCHAN]={
       (ext-120.)*.2,(l.down-r.down)*.16,
       4.*(l.toe+r.toe),4.*(l.toe-r.toe),
       (l.edge+r.edge)*8.,(l.edge-r.edge)*8.,
       o[0],o[1],o[2],o[3]*10.,o[4]*10.,
       (o[21]+o[30])*.4,(o[22]+o[31])*.25,(o[23]+o[32])*.25,
       (o[24]+o[33])*.25,(o[22]-o[31])*.25,(o[23]-o[32])*.25,
       (o[24]-o[33])*.25,(o[37]+o[46]-o[9]-o[18])*5.,
       (o[38]+o[47]-o[10]-o[19])*5.
    };
    for(int j=0;j<VCHAN;j++){
        double *h=a+110+j*9, *f=v+VPAR*j;
        double z=clip1(x[j],4.);
        double d1=clip1(z-h[0],2.);
        double d2=clip1(z-2.*h[0]+h[1],3.);
        double d3=clip1(.5*(z-3.*(h[0]-h[1])-h[2]),3.);
        double q[6]={fabs(d1),fabs(d2),fabs(d3),d1*d1,d3*d3,fabs(z-h[2])};
        h[2]=h[1];h[1]=h[0];h[0]=z;
        for(int k=0;k<6;k++){
            h[3+k]+=.064*(q[k]-h[3+k]);
            f[k]=h[3+k];
        }
        f[6]=f[1]/(.07+f[0]);
        f[7]=f[2]/(.07+f[0]);
        f[8]=f[2]/(.09+f[5]);
    }
}
API void spectrum_b(const double *o,int n,int m,double *v){
    for(int i=0;i<n;i++){
        double a[296]={0.};
        for(int t=0;t<m;t++)vibration_b(a,o+(i*m+t)*51,v+(i*m+t)*VN);
    }
}

/* Static impact response estimator. Generated by v2.b.spectrum. */
static const double vibration_gain_b[1+VN]={
-0.47712794801,0.11333733746,-1.1873644589,0.74724528415,-0.13320635437,-0.070006113149,0.59933723114,0.51424719725,-0.61670442717,0.63117610521,0.4397544367,-0.6594791386,0.83664791252,0.18865345296,-0.20470516298,-0.57965170104,0.33694895531,0.019377216506,-0.84604975609,-1.0953435943,0.65979499151,-0.46863404519,0.54886280817,-0.089516271305,0.11006490813,-0.10464896659,-0.27600714204,1.460685908,0.62629637212,-1.7706103335,-2.1719390205,0.084302447492,7.3427285464,0.14308080473,0.48227161517,0.60580665458,-0.38088366303,-4.9148620751,8.6782198344,-7.3728203557,0.45698357177,-14.673737889,0.51595057751,-2.852898591,1.107969539,0.65431752807,-1.1925679401,3.6387676688,0.66469909391,-4.4726717883,-0.16090950304,1.1993084198,-1.0281935165,-0.16972508732,0.0076027095297,-2.1773038482,1.2408104949,-0.5078559307,-0.40422126856,1.2937793834,-0.0085880109304,-0.41802037832,-0.17409019838,0.019255570171,-0.081691790233,0.29493637514,-0.65585897288,0.21717217704,-0.0691354138,-0.053897945756,-0.20701243684,0.27260163328,-0.061848440377,0.5424095834,-0.20543199879,0.071170701861,-0.40382732027,0.18350818292,0.081199949287,-0.010496388718,-0.00055923953648,0.0009178656557,0.11944719722,-0.39934437641,1.4492118804,-0.40337178596,1.1051298389,-0.49257963538,-0.14505273908,0.019935360568,-0.37464821078,-3.1594129686,0.66575240124,-4.3182057047,-2.4920111333,-0.66055827074,2.6042210159,-0.037161928473,-0.86326899752,3.2626533697,0.97100975215,-0.0094898594917,0.53195044822,-1.4772773738,-0.15301120291,0.66654054418,0.2532663534,-0.21199627084,0.15772126957,0.407501247,-1.1392119527,1.7489891827,0.35192556757,-1.4802103184,0.00047726461547,0.45740443505,-0.46433831026,0.15216225135,-1.2625640728,0.50571922521,0.42509677484,0.071347795793,-0.24860053822,0.63701704134,0.22155076609,-0.67890197601,0.78027235328,0.89246872238,0.077767490175,-0.66176614642,-1.3000281336,0.41472303571,0.19617410087,0.10903754323,0.056496502023,0.026754459877,1.6752303251,0.76499074944,-1.4434567915,-1.9070581042,0.20473435385,0.54004210072,-0.02762243295,0.37200609527,-0.088671747145,0.42978283387,0.044002647345,1.5979024313,-1.0612083241,-0.68557286914,-0.11380779313,0.33861412297,-0.4406614524,-0.34031873508,0.26741992277,0.39153891782,-1.0136306697,-0.041475557031,0.19808746889,0.13832761136,-0.20362736703,0.41047755167,-0.13648779603,-0.35125379896,-0.22477337086,0.28484098031,0.48129873096,-0.031036168458,-0.074482896897,0.41433077542,-0.32632017864,-0.38116684114,-0.2690163776,0.60925846064,-0.21567992519,0.15093665976,0.075298673281,-0.097355811456,-0.3015824523,0.17171944977,-0.25844754279
};

static const double kb[12]={0.46,0.93,0.18,0.78,1.1,0.82,0.025,13,0.41,0.22,0.44,0.124};

static double tandem[12];
API void tune(const double*k){memcpy(tandem,k,sizeof(tandem));}

/* B15. Smooth quadratic forecast from observable body and leg histories.
 * Gating is causal and before motion authority. Body attitude and residuals
 * are not altered on the path to q09. */
static double inertia_b(const double *x,int idle){
    const double *m=sb_model[idle];
    double a[73],s=0.;
    for(int i=0;i<72;i++)a[i]=(x[i]-m[i])*m[72+i];
    a[72]=1.;
    m+=144;
    for(unsigned i=0;i<sizeof(sb_idx)/sizeof(*sb_idx);i++){
        double v=0.;
        for(int j=0;j<73;j++)v+=a[j]*(*m++);
        s+=v*a[sb_idx[i]];
    }
    return s;
}
static double assess_b(const double *o,double *a){
    double x[72];feature_b(o,a,x);
    int forward=o[48]>.05;
    int idle=fabs(o[48])<=.02&&fabs(o[49])<=.02&&fabs(o[50])<=.06;
    double v[VN],z=vibration_gain_b[0];
    vibration_b(a,o,v);
    for(int j=0;j<VN;j++)z+=vibration_gain_b[j+1]*v[j];
    a[104]=bound(z,0.,1.25);
    if(forward)a[105]+=.08*(a[104]-a[105]);
    else if(!idle || a[34]>90.)a[105]=0.;
    if(forward)a[106]=fabs(o[50])>.7?1.:a[106]*.8;
    else if(!idle || a[34]>90.)a[106]=0.;
    a[33]=forward?a[33]+1.:(idle?a[33]:0.);
    a[34]=forward?0.:a[34]+1.;
    a[35]=a[33]>=8. && a[34]<=90.;
    double angle=o[3]*o[3]+o[4]*o[4];
    a[39]=angle>.027?18.:a[39]-1.;
    /* Do not initiate a new rescue during a rebound from a major excursion.
     * Keep the recent peak as a decaying shoulder on the arming envelope. */
    a[107]=a[35]?fmax(angle,a[107]*.996):0.;
    if(!a[35] || a[39]>0. || fabs(o[3])<.020 || angle>.025 || fabs(o[1])>1.9)return -99.;
    if(forward){
        if(x[24]>-.12 || x[48]>-.065 || fabs(o[50])>.38)return -99.;
    }else{
        if(a[34]<3. || x[24]<.21 || x[48]<.07 || o[1]>.94 || o[1]<-.9)return -99.;
    }
    return inertia_b(x,!forward);
}
API void inspect_b(const double*o,int len,int n,double*out){
    for(int i=0;i<n;i++){
        double a[296]={0.};
        for(int t=0;t<len;t++)out[i*len+t]=assess_b(o+(i*len+t)*51,a);
    }
}

static int acceptable_b(const double*o,double risk,const double*k,const double*a){

    /* Stay inside a calibrated contact-response envelope. Unusually
     * high vibration scores may correspond to a compression transient
     * or bias, rather than a uniform yielding surface. Require agreement
     * with the slow pitch estimate and remaining foot reach. */
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double extension=.036*(l.reach+r.reach-12.);
    if(a[107]>.148*.148 || o[3]>-.046)return 0;
    return a[80]<-k[2] && extension<k[1] && a[105]<k[4];

}
static int fire_b(const double*o,double risk,const double*k,const double*a){
    if(a[105]<(a[106]>.5?.69:.71))return 0;
    if(o[3]*o[3]+o[4]*o[4]>.124*.124)return 0;
    if(o[48]>.05){
        if(a[80]>-.12 || o[3]>-.032 || fabs(o[4])>.107 || risk<=.32)return 0;
        return acceptable_b(o,risk,k,a)?1:-1;
    }

    if(o[3]<=.038 || risk<=.44)return 0;
    /* Do not initiate a new transfer when the feet may already be planted. */
    double u2=0.;
    for(int j=0;j<14;j++)if(j<5 || j>=9)u2+=o[20+j]*o[20+j];
    FootB left=foot_b(o,0),right=foot_b(o,1);
    if(u2<4. || fabs(left.down-right.down)<3.6)return -2;
    if(a[106]>.5)return 2;
    if(a[105]<.71 || a[105]>1.15)return -2;
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double reach=.036*(l.reach+r.reach-12.);
    return (fabs(o[1])<k[0] && fabs(o[4])<.084 && fabs(reach)<1.18)?2:-2;
}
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

static const double forward_pitch[392][3]={
{-7.346317127744e-05,0.005995092698482,0.01789940518624},
{-0.03954599294344,-0.03829814766699,-0.03161810282242},
{0.002834088542373,0.004124919904918,0.003215704550778},
{-0.08993352779636,0.07992814706691,0.09561333559771},
{0.002283889925679,-0.07631268817472,-0.1228734824056},
{0.03429324998491,0.02133236628993,0.03160821015066},
{0.03635093294029,0.07108256966329,0.09356631684529},
{0.01782801206639,-0.02226681185597,0.05094431020467},
{-0.09021663766986,-0.1029544112441,-0.1085107661662},
{0.04403158069964,0.1058964349696,0.1036176643972},
{-0.01834602567148,-0.07458306013318,-0.06279619948187},
{-0.02302656890529,-0.007921945227173,-0.009865697270645},
{0.08785405040651,0.0344796144852,-0.007870312292087},
{-0.003180464279999,-0.04195509635372,-0.02941653404306},
{-0.01980698326851,-0.02827862663976,-0.04606409994246},
{-0.07910639751567,-0.143699684478,-0.1407309484059},
{-0.03331780042687,-0.01128414236413,0.005554441527874},
{0.1107336076705,0.1563999908265,0.1602159953741},
{-0.07541828478729,-0.1271471750646,-0.1004616727391},
{0.05528154723637,0.0896501112997,0.1058023034471},
{0.0008729357156731,0.001416104633177,0.002587723847251},
{-0.0009158670360035,0.0001765162230561,0.0004085173570215},
{-0.002397132911801,-0.002146934542302,-0.003152682560586},
{0.001231791445007,0.0004163513893628,0.002478664965393},
{-0.0006106159715276,-0.0009641190585127,-0.002212264469327},
{0.001540693466683,0.001178444532985,0.002811538197387},
{-4.92980325075e-05,0.0003028534236446,-0.001285016161385},
{0.0002606888167878,5.260957545912e-05,0.0009441799190827},
{0.0004802426292824,0.0008826153690276,0.0006379969232292},
{-0.002003760111931,-0.002573287938851,-0.002369649815203},
{0.0008290148374401,0.00086476428007,0.001224085950311},
{0.003543301853263,0.003065702181964,0.002082127545381},
{-0.002367262286833,-0.002540495852353,-0.003560049252986},
{5.150745722855e-05,0.0001899079517705,0.000847170845293},
{0.01023450085549,0.02443302080878,0.03393926924551},
{-0.01574653479705,-0.0197962899855,-0.01281551707565},
{-0.006995982301153,-0.00949527460496,-0.002697733981975},
{0.03566248342549,0.05050110960693,0.06373393742348},
{-0.007577722630781,0.001189401600766,-0.01166140855951},
{-0.04501579184255,-0.03092969059258,-0.005621133132547},
{-0.01118421793613,-0.03215945238787,-0.01495593081396},
{-0.002498353755431,0.01140220548354,0.01560110638369},
{-0.01839037884915,-0.02544415507581,-0.04548189830488},
{-0.006652008796552,-0.01132447822209,-0.008733936438258},
{0.003563242818834,0.001320164094383,0.004953307996347},
{0.0004023155334489,0.005173650152653,-0.000967333259151},
{-0.01293199809867,-0.04556344104994,-0.05278501849395},
{0.003834113275908,0.004227865154927,0.01611667985148},
{0.02140672150024,0.0006187614716432,-0.0171130548589},
{0.03178905405474,0.1087937115793,0.112174716753},
{-0.0003736135766138,0.001197508765179,-0.001833072371317},
{0.01744214280099,0.02985500262938,0.01623692957105},
{0.005741845603475,0.002416517022174,0.008386653187496},
{-0.04273355781571,-0.01459442400737,0.01971277101805},
{0.01561959349681,0.08571439560032,0.07183224206305},
{-0.01353441367723,-0.01213020690565,-0.03575044368777},
{0.01234413495679,0.001840881092652,0.04377021461849},
{-0.03095776998517,-0.05735144576559,-0.05353326877957},
{-0.02965909237609,-0.0212833663119,-0.01051624311546},
{0.05130095617379,0.05723186363974,0.06587154546748},
{-0.001326233821742,-0.02952105462279,-0.001989402604943},
{0.03378021021569,0.02504732620095,0.05093007438407},
{0.01717358813669,-0.02779407869868,-0.0326125016023},
{-0.01109983120396,-0.06327663730545,-0.07844045603433},
{-0.01375034897281,-0.03364980872145,-0.05646275040613},
{0.003531878628185,0.004013400126477,0.004420651016506},
{-0.03705872355778,-0.03821604476861,-0.02123038357226},
{0.002345502298121,-0.0005686669465454,-0.00109429961792},
{-0.5509852912702,-0.1661640158822,0.03411866555409},
{0.001612605696639,0.006892981413333,0.1600411639307},
{-0.02066811774088,0.02833389912415,0.3977095359376},
{-0.006656900664679,-0.009762193135622,-0.0104160958964},
{-0.04697358587066,0.0306399406121,-0.07302560850784},
{0.01307433636282,0.02499236386541,0.01516537489653},
{0.03760198822773,0.02662232691555,0.01439666234294},
{-0.02719966976876,-0.02485636674503,-0.02885521667834},
{0.03565191268849,0.01104972433622,-0.01879331526911},
{-0.07071352207027,-0.0601581842893,-0.04876617736962},
{-0.006027871248693,0.005894920762552,-0.04037029185349},
{0.01719752943897,0.04278948095,0.08949945799622},
{0.0162994622151,0.02835375780375,-0.003143996722818},
{-0.005373810351705,-0.09515037618864,-0.1890604848896},
{0.006371486591531,-0.001215137838148,0.0007476432742334},
{-0.04225122460101,-0.02286664775889,-0.0031206347316},
{-0.002298096803448,0.01971186833996,0.02176220443071},
{0.001290902813153,0.001228203616879,0.001472498586957},
{-0.00122308145684,-0.001170044937252,0.001379009820577},
{0.002465007874053,0.00378929984168,0.003168168380475},
{-0.004269119860744,-0.004260330396082,-0.004300853469382},
{0.002261936189727,0.002616057733455,0.003230014807413},
{0.01087208480855,0.01384650673957,0.007882837458493},
{-0.005387421860802,-0.00590341965901,-0.004929543346705},
{-0.002472812926691,0.0004830758066503,-0.005024136532397},
{-0.0001239725572473,-0.0004377582343797,-0.000470187895301},
{-0.001424254277272,-0.0007864688760358,0.00113133760837},
{0.002488642662041,0.00253728770807,0.006881673923609},
{-0.003565420365689,-0.007537551939225,-0.009245931644502},
{0.0007626997965851,0.0003488756790645,0.0004979618472478},
{-0.002038317900206,-0.00189565216557,-0.000904390587318},
{0.008942658636986,-0.009389623771809,0.000628881171876},
{0.02370765970462,0.05130578077426,0.04392919805862},
{0.07973238873409,0.07104265744019,0.0429684642039},
{-0.01720512171982,-0.02366624842357,-0.01572347095376},
{0.003642881848246,0.02489073088625,0.04325894205359},
{0.02406764400455,0.02636822926294,0.05841683751861},
{-0.04763737817462,-0.02161104629762,-0.002010457166841},
{0.03022654635456,0.0441329162703,0.04642280093168},
{0.01404930303103,-0.01301462691759,0.06526058261858},
{0.01039422922764,0.01793699268836,0.01048224495135},
{-0.04872082859687,-0.05443303439092,-0.05153298932539},
{-0.07697631972549,-0.04750716312001,-0.04168391533079},
{0.003538454668161,0.01493136690466,-0.0005958076684461},
{-0.01066372321353,-0.0191790501861,-0.04266297280827},
{-0.01073798440489,-0.03759389230898,-0.01422557218503},
{0.07160737890427,0.1053878636331,0.148149457424},
{0.0006475812791244,0.005382421575916,0.005755153094971},
{0.0104042699048,0.003696701876496,0.01453825124548},
{0.004174337809273,0.0203266455871,0.02067363789685},
{0.0523727878689,0.04517668251763,0.02871345748659},
{0.005968054455332,0.008938301385751,0.02115411385582},
{-0.0009428896347733,0.01774518377774,0.02457095109823},
{0.001964257536025,0.008261836288687,0.03920258540238},
{-0.03688354345665,-0.02679012837705,-0.006934882266717},
{0.01955644352258,0.03540243146776,0.03888085246308},
{0.0005306652805529,-0.02178898111902,0.02249062995779},
{0.003761876247598,0.00657150584983,0.002749326079154},
{-0.03133630708093,-0.03720321545385,-0.03216892021982},
{-0.05356490121147,-0.0306692192709,-0.02958117475649},
{-0.003918025404696,-0.01207580231161,-0.02654158358645},
{-0.005420122645175,-0.01107482924361,-0.02129809029493},
{0.002810053997091,-0.004494621203076,0.02695741272128},
{-0.01311188791079,-0.01358037411072,-0.04463017961739},
{-0.00309006845137,-0.004310101377894,-0.01005628273507},
{-0.1840682161343,-0.2814365004469,-0.4798176989331},
{0.003493584954144,0.0533152017009,-0.1241382600262},
{0.4820655060646,0.5997168478428,1.045580303961},
{-0.008991525584829,-0.05274397174784,-0.07089911085625},
{0.02146048477607,0.003255347028605,0.05942429591372},
{0.0304096972197,0.08232947745146,0.09044546887629},
{-0.03359027109163,-0.08359177581985,-0.06039933782265},
{-0.0153953405747,0.01872462520985,0.02838450661193},
{0.01621560097675,-0.01841579227532,-0.03296071794009},
{-0.04323001543379,-0.02018930314159,-0.005600964244302},
{0.002658389860183,0.01825967084542,0.05810766736069},
{0.01916253731251,0.01255595313681,0.05387347532536},
{0.006110069663319,0.04131835858481,0.1193170182752},
{0.05033581084906,0.1077076500502,0.1621511799712},
{-0.06125119625833,-0.112706599738,-0.172355878562},
{0.02645761249375,0.05800289333012,0.03908518359763},
{0.01775397140014,-0.006627428649239,-0.0008339927915186},
{-0.0007182095001779,0.006983066005673,0.01210011198045},
{0.001050820728824,-0.0005513913589365,-0.004694753782239},
{-0.007084774235398,-0.01250623803946,-0.01380831868036},
{0.01044832783546,0.01409872587094,0.01315266563176},
{-0.004498441905845,-0.006843213152852,-0.009368075246619},
{-0.003685576777608,-0.004142114410628,0.007401439858593},
{-0.0005351044953887,0.0001521815544258,-0.002771705742621},
{0.002528837550078,0.001545978766021,0.01098321152989},
{0.002392194432312,0.00335759729556,0.004057380217519},
{0.0004750738076271,-0.001203496884155,-0.004083198423389},
{-0.002157307813621,-0.00407751201388,-0.009940986642314},
{0.007841419276935,0.0152741541497,0.02096607237791},
{-0.005539090350176,-0.003408476001092,0.0004074935875445},
{0.004434860652738,0.007919118698953,0.003509308566802},
{-0.002015117445948,-0.006146029494483,-0.04276778530176},
{0.0236524228005,0.0443313602183,0.0833602989441},
{-0.0147181357211,-0.0464137852293,-0.02622051752953},
{-0.0006731871099353,0.01986303332942,0.01591812426593},
{0.009180476227844,0.008835486099509,0.002130367061231},
{-0.03163637967574,-0.0613166212111,-0.1059276322212},
{0.05234691359017,0.05570815771029,0.05551462048639},
{-0.002973666574381,-0.02334265255285,-0.0232464267419},
{0.02907191878367,0.07379733053949,0.08203280569428},
{0.006748981146434,0.008145210158246,-0.01647709926034},
{0.06330067945449,0.109034008564,0.1591878756392},
{0.03292769013217,0.01919888746427,0.03883170333507},
{0.004824803930346,-0.02292109468061,-0.04368984755844},
{-0.003230624049022,-0.005705676568573,-0.01625803366837},
{-0.05433082330271,-0.03988335386678,-0.005157248222712},
{0.02244124217928,0.1945259110289,0.2868141403634},
{-0.001128620264627,0.0007374823260999,0.01036401295314},
{0.0004445733995513,-0.004441557441112,-0.03322009326336},
{0.02238060158032,0.04767955456521,0.08161105882199},
{0.002800157167579,-0.02636160752037,-0.01395625403998},
{0.00186590813069,0.02066289583231,0.0222845094281},
{0.007541041948493,0.01216785574399,0.008275683719333},
{-0.02699695282801,-0.05164962758553,-0.08544993666715},
{0.03796504899097,0.04267638402345,0.04613360108506},
{0.003133323145953,-0.009475061980323,-0.008390503029458},
{0.02487050683117,0.05616263854543,0.07650174519633},
{0.006834388959964,0.008847239615082,-0.0131669667899},
{0.0408641800187,0.07775857581271,0.1232589550904},
{0.009722306789384,0.005862177962733,0.02301917029224},
{0.002561956705022,-0.0246019657556,-0.04832115404969},
{-0.004483764159446,-0.008403215902401,-0.02063686212347},
{-0.05519478769749,-0.9038451453003,0.01344626615409},
{-0.1722579263825,-0.206676387977,-0.3629932438732},
{0.4085995580144,0.5958526739396,0.7843887260614},
{0.4985619375711,0.1864382991172,2.12930729463},
{-0.2790287284362,-0.6415058948791,-0.6944998764217},
{-0.05767349049305,-0.08921273034632,0.09624633022866},
{0.02073940870035,0.2694285035069,0.2203525928009},
{0.7397066634807,0.7066725076857,0.8526208342706},
{0.02121402866331,0.03899207634562,0.08811658083696},
{-0.2623331139735,-0.154920124017,-0.2937351592353},
{0.6487566912516,2.562629125986,2.113190235635},
{0.1800541300998,0.1815241534565,-0.01930909652877},
{-0.1042169715382,-0.207917216454,-0.231725811848},
{-0.03005846815821,-0.2684150463158,-0.2669450556422},
{-0.002369947158203,0.0005863098068881,-0.009338561648675},
{0.001984240017269,-0.0008167259745842,0.00109710828671},
{0.009075646586536,0.01578370555034,0.02082338518751},
{-0.03188098344794,-0.1392270570064,-0.1931070892434},
{-0.03915933983667,-0.07899168013289,-0.06208143298183},
{0.003798515298033,0.01313512791889,0.02549322721141},
{0.00882108953932,0.02128941632961,0.01628477879604},
{-0.00102615122196,0.09772763429998,0.1144851685887},
{0.1471362342787,0.1831424397916,0.18363511405},
{0.07878072499237,0.05863806613838,0.09280148994358},
{0.1697854737026,0.1727405349937,-0.0203196603068},
{0.05581664253113,0.3664875851246,0.8995788919187},
{0.01096688322366,0.002056607129761,0.01311211648536},
{-0.01191250514623,-0.03463241039406,-0.03250142144309},
{-0.4192269180948,-0.23337230288,-0.5074904552167},
{0.06680751103673,0.08457110381264,0.06736375624033},
{0.08724320393232,0.06654166524435,0.1625064194854},
{0.180054130099,0.1815241534561,-0.01930909652931},
{-0.003537804522369,0.2856805174796,0.7811841278461},
{0.003836249973311,-0.009975652428868,0.06385829310177},
{-8.44964701228e-05,-0.003139242579146,-0.03826702220268},
{-0.001415016121096,1.510719196189e-05,-0.0004698217239653},
{0.008384802833085,0.0101973707575,0.01317360107081},
{-0.004216241571387,-0.003409657601168,-0.01506996814369},
{-0.009866525186161,-0.00843964287426,-0.0009709890522061},
{0.03959468427598,0.05390548627108,0.07897981593575},
{0.0007917767553122,0.00222602028844,-0.01056699095076},
{-0.001442027121814,-0.003692982650762,0.002629305811731},
{-0.000213612106247,-0.0004881311073217,-0.0004814202469048},
{-0.00780182593274,-0.013804562988,-0.01483810204626},
{0.00184839164767,0.002019683590516,0.001450024055225},
{-0.00583619028055,0.002863186829186,-0.01833950389645},
{0.006026339331886,0.0582717172867,0.0215948512372},
{-0.001455232162917,-0.001636658728836,0.002222642177349},
{0.0004448434447581,-0.0001828137800142,-0.001762424979335},
{0.05692259718974,0.1476511070836,0.02516870842482},
{-0.04384165419226,-0.07506600573943,-0.06337572811803},
{-0.04757526955116,-0.04432339782175,-0.0200401061522},
{0.1778889307973,0.4947126315539,1.548843494311},
{-0.06004477580577,0.02458346611528,0.282462814547},
{-0.01858164686717,0.001959326125049,0.03318746429505},
{-0.003942362707873,-0.01386605742067,0.03186939196387},
{0.02544735896351,0.03847328247155,0.1559897452076},
{0.04983607892653,0.06915459066325,0.06863683109912},
{0.0223568201464,0.06608977204671,0.08767181617996},
{0.06749596655355,0.2947991274173,0.2387479520345},
{-0.01998001220678,-0.07420844651495,-0.1720187567922},
{-0.01321464683629,-0.02633521100091,-0.1161798326309},
{-0.00920626899297,-0.02220750884148,0.009802899608728},
{-0.07144322359812,0.06083820667077,0.01312688636821},
{-0.01503115963376,-0.05044030513764,-0.09524483573089},
{-0.0009463947971286,-0.04885733002051,0.003504191070996},
{-0.02233438433626,0.2391193124006,0.3831071332786},
{-0.005438827864964,-0.208783597645,-0.06513608529294},
{0.002604800402684,-0.009447811393829,-0.05415240881674},
{-0.004297626533296,-0.01024941141904,0.01331076100663},
{7.882097219851e-05,0.0003210112504564,0.0002969430592243},
{0.003313267218398,0.005332622958611,0.006701586840101},
{-0.002456288563736,-0.0069267446718,-0.001384715043582},
{-0.001837640976947,-0.006018234742366,0.004431844288681},
{0.005728486502248,0.008198486176169,0.007541582662599},
{-0.0003612311989236,0.0003820641965617,-0.001418574308044},
{0.0006902869190649,-6.957599847265e-05,0.0002372195072385},
{0.0001184221520001,6.33461933476e-05,0.0001197622358587},
{-0.0004327213998469,-0.001033497474436,-0.002036016566671},
{0.0001286103017824,7.37518468844e-05,-0.002172139273234},
{-0.01912520172106,-0.03024299284581,-0.0278720224666},
{-0.006737941104376,-0.009734232094253,-0.01022945039529},
{-0.000980941904943,-0.0007033668169574,-0.0007847820389946},
{-4.966304964078e-05,-0.0003415870800362,-0.001403390743245},
{-0.0001334082967243,-0.0002069618205129,-0.00027995770138},
{-0.0006105317800606,0.0001810100361315,0.0003392258899463},
{-0.00323113841981,-0.005318025494075,-0.001858211618072},
{-0.01214529634997,-0.008774004539004,0.01692607475375},
{0.006612466039173,0.006235170397659,0.001264522639245},
{0.001467954925981,0.004296742914605,0.004951927323513},
{0.0004938358570334,-0.0004547413372182,-0.001044919102724},
{0.001312348465438,0.01700449184291,0.03344800659021},
{-0.005181176481117,-0.00696276484864,0.0353727077728},
{-0.02832053984555,-0.06120006309389,-0.06269319620585},
{-0.06298787498424,-0.1281072949025,0.3444598323148},
{-0.02600529996495,-0.009569335915142,-0.0276666355603},
{0.001009458253348,-0.04549549574073,-0.05945068976827},
{0.008038741279555,0.01696387450625,-0.004540967658632},
{0.009918437983872,-0.008591321685035,-0.01838241748778},
{-0.0183892197336,-0.008380163692034,-0.03875751447008},
{-0.00809838804448,0.01676353449215,0.02983971077917},
{0.1384666161109,0.4336128335859,0.1172717396415},
{0.04580484733947,0.1152126340356,0.08833984844678},
{-0.005656907601131,-0.02714371944492,-0.01049181623386},
{-0.01822676373468,-0.01345776315463,-0.00988493573754},
{0.01724775568611,0.003170911933216,0.01588203019562},
{-0.03685576379457,-0.03463766267128,-0.02948321152334},
{0.001316871504457,-0.019304497838,0.001584445019371},
{0.008896000017751,-0.1221689822227,0.131987482403},
{0.05094332013617,0.2596931739222,0.2874472025887},
{-0.006094254881805,-0.008208616270222,0.01587378815448},
{0.006057690562808,0.0004731722589091,0.002259433523636},
{-0.01523845113897,0.006282827688068,-0.01674058256929},
{0.006437332184267,0.02715727649938,0.04395691272538},
{0.05434227421525,0.06930254251536,0.02843841606097},
{0.06786194585371,0.2806638139765,0.1429700541882},
{0.03550078524167,0.0417013643672,0.203252896663},
{-0.03459708833887,-0.02188217938552,-0.02511574554354},
{0.007924440994453,-0.009464168401792,0.02307134558052},
{-0.01424950592791,-0.02704668541336,-0.03496953031077},
{0.006657672048494,-0.007037424832856,-0.01141625768506},
{-0.01405421550762,-0.05829339422468,-0.06632998155167},
{-0.01958699199032,-0.3106205418865,-0.04163505721227},
{-0.0001121747314802,-0.1326257343032,-0.2022053870546},
{-0.01826691040142,-0.01083364706556,-0.0135432498831},
{0.01348520175502,0.01343172527872,-0.001033909751239},
{0.01239507540909,-0.007592111869112,0.02658789311853},
{0.008029496833933,-0.0005268588440099,-0.02322664134415},
{0.03318566935603,-0.001829875266754,0.01049847355441},
{-0.07667260863913,-0.05300570901392,0.1023365539407},
{-0.05715712977014,-0.1264082583526,-0.125530791815},
{-0.01507613282982,0.00942560701029,-0.02377660673166},
{-0.003828759016389,-0.01032858517872,-0.01068610674091},
{-0.00598003137157,-0.03361078664951,-0.04475998515881},
{-0.024579218832,-0.001204590665971,0.02001176533284},
{0.0009237543842117,-0.00186651649459,-0.02506110499163},
{0.00919633571357,0.119314238336,0.1067698717759},
{0.1333196769608,0.10748345619,0.07238701922258},
{0.003792528476808,0.005462157645283,0.006803809408719},
{0.001590106380643,-0.00261193710527,-0.002435942857969},
{-0.0028258244857,-0.006127539192362,-0.001778364537617},
{-0.009017427262671,0.007195681640637,0.01501925888548},
{0.01064131005447,0.008299227958275,-0.01743501995632},
{-0.05577991492243,-0.04600907783376,-0.07767538581018},
{-0.03169917693644,-0.1146525740803,-0.05178906623514},
{0.006897869424807,0.0001762662720295,0.01674717975103},
{-0.00699705707521,-0.002232192233529,-0.000610397390935},
{0.0007374580048864,0.001968126410114,-0.006258553106709},
{-0.01223875795682,-0.002852913643786,0.01247921780375},
{0.0007374580048859,0.001968126410113,-0.00625855310671},
{0.02121402866324,0.03899207634559,0.08811658083686},
{0.06680751103663,0.08457110381244,0.06736375624037},
{-0.0001181066875076,0.00206628794255,0.0005600896294317},
{0.003799356588219,0.0002007068166646,-0.001229887148495},
{-7.733266332362e-05,-9.517831554549e-05,-0.0001670733850004},
{0.0005781107251131,0.001911440708382,0.0007223296233582},
{-0.001911403850802,-0.002610030858571,-0.004963524773009},
{-0.0003769333473507,0.0026955103726,-0.01958424767666},
{0.01781981238899,-0.0001565794214568,-0.01770493384893},
{0.0003150135830706,0.001456768477105,0.003122598023722},
{-0.0001928706323208,-0.0002669638170554,-0.0002233668238125},
{0.0001081892491813,6.23781372633e-05,1.013866088469e-05},
{0.001851173567484,-0.0009135837787592,-0.000386252606469},
{5.411777233908e-05,0.001432124988071,0.004660052066823},
{0.002663113152809,-0.006191961376768,0.003638364164634},
{-0.005372224346167,0.0007676993234776,0.002244987829847},
{-0.0007105374368471,-0.0004578737244296,-0.001079512939008},
{0.0006839051466014,0.0005293842503685,0.0001301234214028},
{-0.00544298999518,-0.001717993469606,-0.00437824385752},
{0.03176824468914,0.02850293810896,0.01015503919228},
{-0.009006579531854,-0.01082654895816,0.008361945914096},
{0.03417775237396,-0.02320037684362,-0.07707037667403},
{-0.1872645870681,0.03289239607513,0.135406620234},
{0.000851570600607,0.001664152918032,0.007749185653763},
{0.003283540234226,0.006467013249553,0.002642834030583},
{0.05472069088957,0.22529268747,0.1548183755635},
{-0.0391254492161,-0.07006878028962,-0.09182055045674},
{0.003723598145925,-0.05488671227771,-0.0225879841635},
{0.05927757432237,-0.1126372262926,-0.9027935172209},
{-0.03439395462181,0.1262110249052,0.1498945347379},
{0.02140672150026,0.0006187614717133,-0.0171130548589},
{-0.02322505545662,0.005764238793523,-0.02739668965868},
{0.003678525147192,0.02027426326928,0.01138307938294},
{0.1616513596635,0.2469904829165,0.6766625327828},
{-0.09707288312057,-0.3986208394514,-0.1281553686364},
{0.01166969622769,0.03992719126024,-0.220331115099},
{0.01263630313252,0.03146233963462,-0.02002836106687},
{0.03178905405487,0.1087937115793,0.1121747167526},
{0.02177332412575,0.07451623885982,0.07683199576699},
{-0.0002558997033252,0.0008202114615675,-0.001255528988648},
{0.02111208666889,0.03007669223826,0.04110665135913},
{-0.002669201023465,-0.01448183524304,-0.006243192805459},
{-0.005074215213377,-0.002038125000238,-0.01229670252688},
{-0.05289143992894,-0.1120179859904,-0.05471298358896},
{-0.0003736135766164,0.001197508765174,-0.00183307237134},
{-0.0002558997033266,0.0008202114615642,-0.001255528988654},
{-0.01730515815826,-0.01881679012811,-0.02294434190891}
};

static double pitch_f(double*a,const double*o,const double*u){
    double x[66],f[392],y[3]={0};
    for(int i=0;i<51;i++)x[i]=o[i];
    /* Same precision for offline screen and the real controller. */
    for(int i=0;i<14;i++)x[51+i]=(double)(float)u[i];
    x[65]=1.;
    look_features(a+64,x,f);
    for(int i=0;i<392;i++){
        y[0]+=forward_pitch[i][0]*f[i];
        y[1]+=forward_pitch[i][1]*f[i];
        y[2]+=forward_pitch[i][2]*f[i];
    }
    double risk=.75*y[1]+.25*y[2];
    if(y[0]>risk)risk=y[0];
    a[29]=y[0];a[30]=y[1];a[31]=y[2];
    return risk;
}



static void read_signature(double*a,const double*o){}
/* a=3504..3799 (inertial), b=3800..4095 (support). */
static double prediction(double*a,const double*o,const double*u){
    double*b=a+296;
    double h=assess_b(o,b);
    pitch_f(a,o,u);
    int event=(h==-99.?0:fire_b(o,h,kb,b));
    if((event==2||event==-2)&&b[106]<.5)event=0;
    a[39]=event;
    a[61]=b[35];
    return h;
}

static int eligible_pair(double*a,const double*o,double risk){
    const double*k=tandem;
    double near=a[29],mid=a[30],far=a[31];
    double forecast=.75*mid+.25*far;
    double mag=o[0]*o[0]+o[1]*o[1]+.20*o[2]*o[2];
    /* Refuse a probable natural reversal, and avoid correcting while
       the joint motion is dominated by a large roll/yaw component. */
    return forecast>=k[0] && (mid-near)>k[1] && far-mid>k[3] &&
        mag<k[5]*k[5] && fabs(o[0])<k[9] && fabs(o[2])<k[10] && risk>=k[11];
}
static int update(double*a,const double*o,double risk){
    if(!a[61])a[38]=0.;
    int event=(int)a[39];
    if(event==0)return 0;
    if(a[38]==0. || (a[38]==-1. && (event==2||event==-2))){
        if(event==1 && !eligible_pair(a,o,risk))event=-1;
        a[38]=event;
    }
    return a[38]==(event<0?-event:event);
}
API int adaptive(const double*p,double*s,const double*o,double*u){
    double *a=s+3800;
    const double *k=kb;
    int ret=control(p,s,o,u);
    if(ret||s[0]!=NORMAL)return ret;
    a[19]+=1.;
    double*inertial=s+3504;
    double risk=prediction(inertial,o,u);
    if(update(inertial,o,risk))a[22]=218.+fabs(k[7]);
    a[109]=inertial[38];
    if(!a[35] && a[22]>fabs(k[7]))a[22]=fabs(k[7]);
    if(a[22]<=0.){a[0]=a[23]=a[24]=a[25]=0.;return APPLIED;}
    if(!a[20])a[21]=a[19];
    a[20]+=1.;
    a[0]=k[5]*bound(a[22]/(fabs(k[7])+.0001),0.,1.);
    a[22]-=1.;
    double b[14];
    if(o[48]>.05 && !s[590]){
        double x[51];memcpy(x,o,sizeof(x));
        /* Share the straight regulator's estimated heading, no absolute yaw. */
        x[50]+=clip1(k[3]*(.18-4.*s[160]-.18*s[161]),.80);
        stance_b(x,b);
    }else stance_b(o,b);
    /* Dampen a burst of actuator lag during a rapid rotation, while
     * keeping the rescue engaged. Do not suppress the first rescue frame. */
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double phase=clip1((r.down-l.down)*.08,1.);
    double next=clip1((b[3]+b[12])*2.25,1.);
    double req=(a[109]==2.?0.:k[6])*(.75*next+.25*phase);
    a[25]+=clip1(req-a[25],.035);
    double left=fmax(0.,a[25]),right=fmin(0.,a[25]);
    b[2]+=.5*left;b[3]+=left;b[4]+=.5*left;
    b[11]+=.5*right;b[12]+=right;b[13]+=.5*right;
    double rate=o[0]*o[0]+o[1]*o[1]+o[2]*o[2],residual=0.;
    for(int j=0;j<14;j++)if(j<5 || j>=9){
        double r=o[34+j]-o[6+j]; residual+=r*r;
    }
    double surge=bound((rate-6.25)/3.,0.,1.)*bound((residual-1.21)/.48,0.,1.);
    a[23]=a[24]>0.?fmax(surge,.68*a[23]):0.;
    a[24]+=1.;
    for(int i=0;i<14;i++){
        double g=1.;
        if(i==0||i==9)g*=.5;
        double v=u[i]+a[0]*g*clip1(b[i]-u[i],k[8]);
        v+=k[9]*(v-o[34+i])*a[0];
        u[i]=o[34+i]+clip1((v-o[34+i])*(1.-a[23]*(a[109]==2.?0.:.44)),.39);
    }
    if(allocate(u))return lockout(s,10);
    inside(s,u,1.);
    return APPLIED;
}



