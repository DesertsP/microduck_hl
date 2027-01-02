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

/* Cross experiment. Timing from the causal forecast, correction from B02.
   Hysteresis affects only the requested walk and its settling period.
   No command is fed back to the environment or to the scorer. */
static double g_bridge[12];

API void tune(const double*k){memcpy(g_bridge,k,sizeof(g_bridge));}
static double prediction(double*a,const double*o,const double*u){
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
    double v=o[3]+clip1(.055*(o[2]*o[4]-o[1]*o[5]),.15);
    a[25]+=.30*(v-a[25]);
    a[26]+=(pred-a[26])*.65;
    double risk=a[26];
    int recent=eligible(a,o);
    if(risk<k[0]-.03)a[35]=0.;
    int unstable=risk>=k[0] && o[3]<-.033;
    int first=a[22]<=0.;
    double evidence= k[1]<0.?(.5*a[39]+.5*a[61]):a[39];
    int ready=recent && o[48]>.055 && !a[35] && evidence>=fabs(k[1]);
    double radius2=o[3]*o[3]+o[4]*o[4];
    /* Reject disturbances not consistent with a forward stepping phase.
       Magnitude gates are shared by the two sides. Out-of-distribution
       sensor response is not a reason for stronger control. */
    double rate2=o[0]*o[0]+o[1]*o[1]+.20*o[2]*o[2];
    int permitted=fabs(o[49])<.025 && fabs(o[50])<.1 &&
                  rate2<=1.76*1.76 && a[39]<=1.145 && fabs(o[1])<1.1;
    int timely=permitted && radius2<k[5]*k[5]
               && a[30]-a[29]>=.002 && (a[31]-a[30])>=-.010;
    int trigger=unstable && recent && (!first || (ready && timely));
    if(first && unstable && !trigger)a[35]=1.;
    /* A declined intervention stays declined until a calmer interval.
       No new burst in response to a late sample of the same transient. */
    int quiet=radius2<.0049 && rate2<.90 && risk<.076;
    if(a[271]>0.){
        if(quiet)a[271]-=1.;
        else a[271]=30.;
    }
    if(first && trigger){
        double sq=0.;
        for(int i=0;i<14;i++)if(i<5||i>=9){
            double r=o[i+34]-o[i+6];
            sq+=r*r;
        }
        /* Roll-dominated and yaw-dominated angular motion require
           different contact margins. Limit total oblique motion also. */
        double yaw=fabs(o[2]), roll=fabs(o[0]);
        double forecast=-o[3]-.026*clip1(o[1],.8);
        int budget=yaw<=k[9] && roll<=k[3] && yaw*roll<2.65 &&
                   sq<k[10]*k[10] && -o[3]>k[11] && forecast>.041;
        if(!budget)a[271]=30.;
        if(a[271]>0.)trigger=0;
    }
    if(trigger)a[22]=fabs(k[6])+k[7];
    if(!recent && a[22]>k[7])a[22]=k[7];
    /* 20. controls return time, not initial risk. A very small
       negative k[2] is the constant-speed, yaw-matched control. */
    double target=trigger?1.:(a[22]>k[7]?.5:0.);
    if(20.>0. && a[22]>0.){
        int safe=fabs(a[25])<.076 && fabs(a[26])<.069 && fabs(o[1])<.94
                 && fabs(o[4])<.086 && !trigger;
        a[36]=bound(a[36]+(safe?1.:-2.),0.,38.);
        if(trigger)a[36]=0.;
        double recover=bound((a[36]-20.)/8.,0.,1.);
        /* Gradual speed return when yaw and pitch recover, accelerated
           when the support begins to resemble its hard reference. */
        double firm=bound((.5-a[39])*3.,0.,1.);
        target*=1.-recover*(20.>0.?(k[6]<0.?firm:1.):0.);
        if(k[6]<0. && firm>.85 && recover>=1. && a[22]>k[7])a[22]=k[7];
    }else a[36]=0.;
    a[23]+=bound(target-a[23],-.035,.20);
    a[0]=a[22]<=0.?0.:bound(a[22]/(k[7]+.00001),0.,1.);
    if(a[22]>0.)a[22]-=1.;
    return a[0]>0.;
}

static int core_v2(const double*p,double*s,const double*o,double*u){
    double *a=s+3800;
    const double*k=g_bridge;
    int ret=control(p,s,o,u);
    if(ret||s[0]!=NORMAL)return ret;
    a[19]+=1.;
    read_signature(a,o);

    /* Reserve 3498..3499 after the 296-value braking state. Re-arm when
       neither controller has pending writes and 30 calls have stayed quiet.
       Never force a change of owner during a continuous command. */
    int calm=fabs(o[48])<.02 && fabs(o[49])<.02 && fabs(o[50])<.06 &&
             o[3]*o[3]+o[4]*o[4]<.0049 &&
             o[0]*o[0]+o[1]*o[1]+o[2]*o[2]<.81;
    if(!calm || s[3822]>0. || s[3522]>0.)s[3498]=0.;
    else if(++s[3498]>=30.)s[3499]=0.;
    double pred=prediction(a,o,u);
    if(s[3499]==2.){
        a[0]=a[22]=a[23]=a[36]=0.;
        return APPLIED;
    }
    if(!update(a,o,pred))return APPLIED;
    s[3499]=1.;

    if(a[20]==0.)a[21]=a[19];
    a[20]+=1.;
    double v[61],b[14];
    memcpy(v,o,sizeof(v));
    
    double speed=fabs(k[2]);
    int reorient=(k[2]<0.);
    if(o[48]>.055){
        double amount=a[23]*speed;
        v[48]=bound(o[48]*(1.-amount),.055,o[48]);
        if(reorient && !s[590] && fabs(o[50])<.06){
            /* Correct accumulated yaw bias only while following a straight
               command. Reuse the base controller's current yaw estimate. */
            v[50]=bound(.15-3.6*s[160]-.18*s[161]-3.2*s[168]-4.8*s[167],-.65,.65);
            v[49]=bound(.009-1.5*s[167]-.2*s[168],-.032,.032);
        }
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


/* Offline leg feedback coefficients, generated by v2.b.fit. */
static const double post_gain_b[17472]={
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
static void post_feature_b(const double *o,double *a,double *x){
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
        for(int t=0;t<len;t++)post_feature_b(o+51*(len*i+t),a,x+B_WIN*(len*i+t));
    }
}

/* v2.b.forecast, q09-only inertial prognosis. */
static const int post_sb_idx[]={0,1,2,4,6,7,9,11,13,18,19,20,24,25,26,27,30,31,32,35,37,48,50,51,54,59,72};
static const double post_sb_model[2][2115]={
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
static void post_vibration_b(double *a,const double *o,double *v) {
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
        for(int t=0;t<m;t++)post_vibration_b(a,o+(i*m+t)*51,v+(i*m+t)*VN);
    }
}

/* Static impact response estimator. Generated by v2.b.spectrum. */
static const double post_vibration_gain_b[1+VN]={
-0.47712794801,0.11333733746,-1.1873644589,0.74724528415,-0.13320635437,-0.070006113149,0.59933723114,0.51424719725,-0.61670442717,0.63117610521,0.4397544367,-0.6594791386,0.83664791252,0.18865345296,-0.20470516298,-0.57965170104,0.33694895531,0.019377216506,-0.84604975609,-1.0953435943,0.65979499151,-0.46863404519,0.54886280817,-0.089516271305,0.11006490813,-0.10464896659,-0.27600714204,1.460685908,0.62629637212,-1.7706103335,-2.1719390205,0.084302447492,7.3427285464,0.14308080473,0.48227161517,0.60580665458,-0.38088366303,-4.9148620751,8.6782198344,-7.3728203557,0.45698357177,-14.673737889,0.51595057751,-2.852898591,1.107969539,0.65431752807,-1.1925679401,3.6387676688,0.66469909391,-4.4726717883,-0.16090950304,1.1993084198,-1.0281935165,-0.16972508732,0.0076027095297,-2.1773038482,1.2408104949,-0.5078559307,-0.40422126856,1.2937793834,-0.0085880109304,-0.41802037832,-0.17409019838,0.019255570171,-0.081691790233,0.29493637514,-0.65585897288,0.21717217704,-0.0691354138,-0.053897945756,-0.20701243684,0.27260163328,-0.061848440377,0.5424095834,-0.20543199879,0.071170701861,-0.40382732027,0.18350818292,0.081199949287,-0.010496388718,-0.00055923953648,0.0009178656557,0.11944719722,-0.39934437641,1.4492118804,-0.40337178596,1.1051298389,-0.49257963538,-0.14505273908,0.019935360568,-0.37464821078,-3.1594129686,0.66575240124,-4.3182057047,-2.4920111333,-0.66055827074,2.6042210159,-0.037161928473,-0.86326899752,3.2626533697,0.97100975215,-0.0094898594917,0.53195044822,-1.4772773738,-0.15301120291,0.66654054418,0.2532663534,-0.21199627084,0.15772126957,0.407501247,-1.1392119527,1.7489891827,0.35192556757,-1.4802103184,0.00047726461547,0.45740443505,-0.46433831026,0.15216225135,-1.2625640728,0.50571922521,0.42509677484,0.071347795793,-0.24860053822,0.63701704134,0.22155076609,-0.67890197601,0.78027235328,0.89246872238,0.077767490175,-0.66176614642,-1.3000281336,0.41472303571,0.19617410087,0.10903754323,0.056496502023,0.026754459877,1.6752303251,0.76499074944,-1.4434567915,-1.9070581042,0.20473435385,0.54004210072,-0.02762243295,0.37200609527,-0.088671747145,0.42978283387,0.044002647345,1.5979024313,-1.0612083241,-0.68557286914,-0.11380779313,0.33861412297,-0.4406614524,-0.34031873508,0.26741992277,0.39153891782,-1.0136306697,-0.041475557031,0.19808746889,0.13832761136,-0.20362736703,0.41047755167,-0.13648779603,-0.35125379896,-0.22477337086,0.28484098031,0.48129873096,-0.031036168458,-0.074482896897,0.41433077542,-0.32632017864,-0.38116684114,-0.2690163776,0.60925846064,-0.21567992519,0.15093665976,0.075298673281,-0.097355811456,-0.3015824523,0.17171944977,-0.25844754279
};

static const double post_kb[12]={0.46,0.93,0.18,0.78,1.1,0.82,0.025,13,0.41,0.22,0.44,0.124};

/* B15. Smooth quadratic forecast from observable body and leg histories.
 * Gating is causal and before motion authority. Body attitude and residuals
 * are not altered on the path to q09. */
static double post_inertia_b(const double *x,int idle){
    const double *m=post_sb_model[idle];
    double a[73],s=0.;
    for(int i=0;i<72;i++)a[i]=(x[i]-m[i])*m[72+i];
    a[72]=1.;
    m+=144;
    for(unsigned i=0;i<sizeof(post_sb_idx)/sizeof(*post_sb_idx);i++){
        double v=0.;
        for(int j=0;j<73;j++)v+=a[j]*(*m++);
        s+=v*a[post_sb_idx[i]];
    }
    return s;
}
static double post_assess_b(const double *o,double *a){
    double x[72];post_feature_b(o,a,x);
    int forward=o[48]>.05;
    int idle=fabs(o[48])<=.02&&fabs(o[49])<=.02&&fabs(o[50])<=.06;
    double v[VN],z=post_vibration_gain_b[0];
    post_vibration_b(a,o,v);
    for(int j=0;j<VN;j++)z+=post_vibration_gain_b[j+1]*v[j];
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
    return post_inertia_b(x,!forward);
}
API void post_inspect_b(const double*o,int len,int n,double*out){
    for(int i=0;i<n;i++){
        double a[296]={0.};
        for(int t=0;t<len;t++)out[i*len+t]=post_assess_b(o+(i*len+t)*51,a);
    }
}

static int acceptable_b(const double*o,double risk,const double*k,const double*a){

    /* Stay inside a calibrated contact-response envelope. Unusually
     * high vibration scores may correspond to a compression transient
     * or bias, rather than a uniform yielding surface. Require agreement
     * with the slow pitch estimate and remaining foot reach. */
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double extension=.036*(l.reach+r.reach-12.);
    double predicted=o[3]+clip1(.04*(o[2]*o[4]-o[1]*o[5]),.06);
    if(a[107]>.150*.150)return 0;
    /* The yaw channel on the nominal support law lags when the foot
     * reaches forward. Avoid extending that phase in a surge. */
    if(extension>.78 && risk<.37)return 0;
    if(extension>.60 && (o[1]<-.5 || o[1]>.18))return 0;
    if(fabs(o[4])>.070 && a[107]>.130*.130)return 0;
    if(o[48]>.24 && o[3]>-.046 && predicted>-.050)return 0;
    return a[80]<-k[2] && extension<k[1] && a[105]<k[4];

}
static int post_fire_b(const double*o,double risk,const double*k,const double*a){
    if(a[105]<(a[106]>.5?.69:.71))return 0;
    if(o[3]*o[3]+o[4]*o[4]>.124*.124)return 0;
    if(o[48]>.05){
        if(a[80]>-.12 || o[3]>-.032 || fabs(o[4])>.107 || risk<=.32)return 0;
        return acceptable_b(o,risk,k,a)?1:-1;
    }

    if(a[106]<=.5)return 0;
    if(o[3]<=.038 || risk<=.44)return 0;
    /* Do not initiate a new transfer when the feet may already be planted. */
    double u2=0.;
    for(int j=0;j<14;j++)if(j<5 || j>=9)u2+=o[20+j]*o[20+j];
    FootB left=foot_b(o,0),right=foot_b(o,1);
    if(u2<4. || fabs(left.down-right.down)<3.6)return -2;
    return 2;
}

/* Independent late-stop catch. Do not replace an already authorized
 * intervention. Hold a failed contact check for the remainder of this stop. */
static int late_brake_b(const double*o,const double*a){
    if(!a[35] || a[39]>0. || a[34]<22. || a[105]<.71 || a[105]>1.12)return 0;
    if(fabs(o[48])>.02 || fabs(o[49])>.02 || fabs(o[50])>.06)return 0;
    if(o[3]>-.070 || fabs(o[2])>1.5 || fabs(o[1])>1.9 || fabs(o[4])>.060)return 0;
    if(o[3]*o[3]+o[4]*o[4]>.021 || a[50]>-.34 || a[51]>-.17)return 0;
    double pred=o[3]+clip1(.060*(o[2]*o[4]-o[1]*o[5]),.090);
    if(pred>=-.105)return 0;
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double extension=.036*(l.reach+r.reach-12.);
    double omega2=o[0]*o[0]+o[1]*o[1]+o[2]*o[2];
    if(extension>.95 || omega2>1.6*1.6 || a[107]>.152*.152)return -3;
    return 3;
}
static int post_wake_b(const double*o,double*a){
    double risk=post_assess_b(o,a);
    if(!a[35])a[109]=0.;
    if(a[109]==-3.)return 0;
    if(a[109]<=0. || a[109]==3.){
        int late=late_brake_b(o,a);
        if(late){
            if(a[109]<=0.)a[109]=late;
            return a[109]==3.;
        }
    }
    if(risk==-99.)return 0;
    int event=post_fire_b(o,risk,post_kb,a);
    if(event==0)return 0;
    if(a[109]==0. || (a[109]==-1. && (event<0?-event:event)==2))a[109]=event;
    return a[109]==(event<0?-event:event);
}
API void post_grid_b(const double*o,int len,const double*k,int n,int*when){
    double orig[12];memcpy(orig,post_kb,sizeof(orig));
    for(int j=0;j<n;j++){
        double a[296]={0.};memcpy(post_kb,k+12*j,sizeof(post_kb));
        when[j]=-1;
        for(int t=0;t<len;t++)if(post_wake_b(o+51*t,a)){when[j]=t;break;}
    }
    memcpy(post_kb,orig,sizeof(post_kb));
}

API int post_screen_b(const double*o,int n){
    double a[296]={0};
    for(int i=0;i<n;i++)if(post_wake_b(o+51*i,a))return i;
    return -1;
}
static void post_stance_b(const double*o,double b[14]){
    double z[24];phase_b(o,z);
    for(int j=0;j<14;j++)b[j]=0.;
    for(int i=0;i<24;i++){
        const double *m=post_gain_b+i*52*14;
        if(!z[i])continue;
        for(int h=0;h<52;h++){
            double v=(h==51?1.:o[h])*z[i];
            for(int j=0;j<14;j++)b[j]+=v*(*m++);
        }
    }
}

/* The post-turn observer owns offsets 3500..3795. */
static int after_turn(double*s,const double*o,double*u,int primary_active){
    double*a=s+3500;
    const double*k=post_kb;
    a[19]+=1.;
    if(post_wake_b(o,a)){a[22]=218.+fabs(k[7]);a[31]=(a[109]==3.);}
    if(!a[35] && a[22]>fabs(k[7]))a[22]=fabs(k[7]);
    if(primary_active||s[3499]==1.){
        a[0]=a[22]=a[23]=a[24]=a[25]=0.;
        return APPLIED;
    }
    if(a[22]>0.)s[3499]=2.;
    if(a[22]<=0.){a[0]=a[23]=a[24]=a[25]=0.;return APPLIED;}
    if(!a[20])a[21]=a[19];
    if(!s[3820])s[3821]=s[3819];
    s[3820]+=1.;
    a[20]+=1.;
    a[0]=k[5]*bound(a[22]/(fabs(k[7])+.0001),0.,1.);
    s[3800]=a[0];
    a[22]-=1.;
    double b[14];
    if(o[48]>.05 && !s[590]){
        double x[51];memcpy(x,o,sizeof(x));
        /* Share the straight regulator's estimated heading, no absolute yaw. */
        x[50]+=clip1(k[3]*(.18-4.*s[160]-.18*s[161]),.80);
        post_stance_b(x,b);
    }else post_stance_b(o,b);
    /* Dampen a burst of actuator lag during a rapid rotation, while
     * keeping the rescue engaged. Do not suppress the first rescue frame. */
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double phase=clip1((r.down-l.down)*.08,1.);
    double next=clip1((b[3]+b[12])*2.25,1.);
    double req=((a[109]==2. || a[31]>0.)?0.:k[6])*(.75*next+.25*phase);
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
        u[i]=o[34+i]+clip1((v-o[34+i])*(1.-a[23]*((a[109]==2. || a[31]>0.)?0.:.44)),.39);
    }
    if(allocate(u))return lockout(s,10);
    inside(s,u,1.);
    return APPLIED;
}




API int adaptive(const double*p,double*s,const double*o,double*u){
    int code=core_v2(p,s,o,u);
    if(code||s[0]!=NORMAL)return code;
    return after_turn(s,o,u,s[3800]>0.);
}
