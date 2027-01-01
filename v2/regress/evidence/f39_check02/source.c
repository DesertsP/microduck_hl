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


/* Offline affine fit, dev01 only, 21909 observations. */
static const double feedback[14][66]={
{-0.00506699752148, -0.0117671819114, -0.00853566620957, 0.600997914055, 0.231669368684, 1.38823704236, 0.473721311969, -0.474909589432, 0.0859286726289, -0.203712744945, -0.0126518329057, -0.106245375606, 0.031948661621, 0.138685633202, -0.204219394386, 0.129225448878, -0.367610215389, 0.0388025984445, -0.169738414876, 0.246513684125, 0.00274124329622, 0.0104406203161, -0.00562291981779, 0.00775604392552, -0.00040355170146, 0.00858905788461, -0.0129518794101, -0.000775645327472, -0.00607869138729, 0.0109624971714, -0.00374521773564, 0.000788058221614, 0.00153484624419, -0.00583048357863, 0.169470166741, -0.0311259828571, 0.0217552752591, 0.0756429122432, -0.0458896845258, -0.0336150126394, -0.0932863944979, 0.104834408677, 0.0463618553435, 0.0438358724019, -0.0478999028971, 0.0670938833319, -0.0682670333006, 0.0232027968033, -0.23684058132, -1.61805788259, -0.0121215789677, 0.771894204916, -0.0581264356942, -0.0181935916431, 0.0403859243401, -0.00270265714243, 0.172932446485, -0.104442366459, 0.200076460744, -0.193274476957, -0.0295088889086, -0.0149560885201, -0.0115543444324, -0.0293897220668, -0.0848696049906, 0.036669270006},
{-0.00464416590893, -0.0238121118198, 0.00244298106454, -0.307405057641, -0.147461584602, 0.874070192504, -0.45314065037, 0.286273272001, -0.0200142824861, -0.0319190556254, 0.103064371212, 0.0449154570149, 0.174374239495, -0.150328590504, 0.304776162872, -0.072938928928, 0.00925789219995, -0.0275971780929, 0.0726113351973, -0.00190226140535, 0.000155955242727, -0.00897880073144, 0.00268760351177, 0.00389544747159, 0.0072783979151, -0.00816552466272, -3.57790345218e-05, 0.0017872833048, 0.00546319977615, 0.00100886583526, -0.00673245249595, 0.00359978460929, -0.0050809121018, 0.00373767290796, -0.102359764446, 0.0426979950774, 0.079644599607, 0.06398811508, -0.0145431423415, -0.176949016885, -0.0744402312984, -0.0675261123478, -0.0561929606614, 0.0992252172524, -0.0879455582389, -0.150782378514, -0.0716069270337, 0.0183753811331, -0.0390593996381, 0.545094154503, -0.00938879696899, -0.00664256199313, 0.832752745177, 0.0182655551301, -0.0425892113485, 0.0377405801194, 0.123274920698, 0.179749956087, -0.0143119218452, 0.236298151789, 0.00962566377949, 0.145336607536, 0.143482684525, 0.0736918977559, -0.0845785361111, -0.0177449408752},
{0.0114011202267, 0.0114801397409, 0.0234943961573, -0.417732637713, -0.218555144198, 1.77590430287, -0.450686512434, 0.436505129902, -0.298244142858, 0.191710700488, 0.0856183938446, -0.109925519238, -0.0286740720299, -0.113256019058, 0.076798621126, -0.236401305659, -0.0708647955777, 0.180016017773, -0.190703545342, 0.193810515747, -0.00302903035022, -0.00344707155868, 0.0171849093062, -0.00276123470096, 0.0150119946926, -0.0114263857273, 0.00346544210229, 0.00295642320967, 0.0159334171328, -0.0147301128012, 0.00243040104607, 0.0174449287784, -0.00829253014797, 0.000751517988222, 0.00892764514563, 0.0770844812602, 0.0916071650362, 0.0587223910353, 0.193096364065, 0.142869838805, 0.30669702038, 0.0619597427985, -0.249945782562, -0.115667234228, -0.108850304812, -0.060835951038, 0.116979736824, 0.175574029327, 0.133513063702, -0.410519220043, -0.0239621196359, 0.126222283608, 0.0393312749384, 0.802096877742, 0.00620174332528, -0.0719079184845, -0.119975569801, -0.284863592454, -0.288524373056, 0.640663656057, 0.0100347366884, 0.0890633725319, 0.059403145684, -0.11722258037, 0.0218842358431, 0.00446132813984},
{0.0101819610255, 0.0183220606181, -0.00301323247305, -0.539514015203, 0.121142942731, -0.107444087265, 0.180207162312, -0.0705253998859, -0.285366540234, 0.0122259941378, -0.162482373762, 0.0199274741057, -0.207686134371, 0.0354106167356, -0.00718186682289, 0.0630624189121, -0.146557525019, -0.0826556253356, 0.0100431978117, -0.13406435582, -0.00401226762605, 0.00242050234597, 0.00388738963571, 0.00798304888444, -0.00229908694333, -0.00972508267183, 0.000454073494063, -0.00272210810036, -0.0156235543567, 0.0129645882861, -0.00378784448121, -0.0185651720973, 0.0108077471783, -0.00221093040514, -0.000928235873011, -0.0726502488382, -0.00435964821333, -0.00556981149092, 0.014622618632, -0.0628388548519, -0.105429233889, 0.0562056739307, -0.12036908266, -0.0177380201496, -0.0436709019772, -0.0538694373938, -0.102782644624, -0.0373919827456, 0.150234741419, 0.2377199823, 0.0124511697178, -0.156914588464, -0.0901737144544, 0.0754970316135, 0.872996659495, -0.0733388316699, -0.0967981444156, 0.110157409149, 0.12735220718, -0.0159823364329, 0.107428094461, -0.00735392777506, 0.0899533366176, 0.270810570042, -0.109969628816, -0.0291005543201},
{-0.0181338705214, 0.00847005083344, 0.00913899403035, -0.133400809479, 0.160826657384, -0.878770542149, -0.353481996911, 0.435621689376, 0.155028136345, -0.144670615033, -0.124957556447, -0.153055606553, 0.0196873019023, -0.0958381961346, 0.17839123184, 0.0535902912081, 0.0879082596442, -0.310278337213, 0.452508113001, -0.41224452009, -0.00934057248846, -0.000907693575751, -0.00503406842764, 0.000488009905694, 0.00657215306852, -0.00984406354204, -0.0021876353027, 0.00469368387382, -0.00552843046538, 0.00580240675657, -0.0108509463284, -0.00236390865349, -0.000762430189969, -0.00402327704934, -0.269788358142, 0.00541507731213, -0.138424708569, 0.125999140564, 0.175002193972, -0.146800319212, 0.213114658473, 0.0109526900511, 0.1721193732, 0.223353367253, 0.0645375158365, 0.0183804712088, 0.0550867572349, -0.114671421209, -0.124247664555, 0.4014908674, -0.00934883462451, 0.164602630168, 0.227552766065, 0.052885992829, -0.103595764204, 0.547245903353, -0.042114874012, 0.00405834146664, -0.13663909435, -0.232620935906, -0.198573749837, -0.0738133246274, 0.0121940749653, -0.0325291689995, 0.131274751401, -0.0776004055964},
{-0.0089851174092, -0.00371749941429, 0.000271384650199, -0.128086041641, 0.141019646156, -0.6736008937, 0.00227429725561, -0.140819553092, -0.072029607711, 0.116878091094, 0.0155741534774, 0.0961416773692, -0.0546814908377, 0.0637487293254, 0.118112866199, 0.00462364357765, 0.0217005120265, -0.0677192660616, -0.0707373556101, -0.151717812326, 0.00596236181545, -0.000334542429305, 0.00219402397466, 0.00278060246227, -0.00141251676664, 0.00425107229802, -0.0047953364629, 0.00304123585032, -0.000962233309117, -0.00148247749759, 0.000245405699669, 0.00370191894701, 0.000636937014095, 0.00794715712404, 0.0123178299683, -0.00786352180719, 0.0275714641987, 0.0113234638812, -0.0423975270352, 0.123772132105, 0.0495547032324, 0.00458631132486, -0.153689925823, -0.0639526475056, -0.0220350784838, -0.0354990994893, 0.0335921481842, 0.0407111855353, 0.0159193801683, -0.184339713389, 0.00107498483303, 0.0510497831417, -0.0809685123995, -0.0505074259685, 0.0088300508484, 0.0133222686073, 0.634422618195, -0.231552295974, -0.0155541187807, 0.243640620321, 0.00598788358529, 0.023883488141, 0.0675109832803, -0.0362301011303, -0.0513535990024, -0.0163565873663},
{-0.00662586749624, 0.00861176454475, -0.00144171550995, 0.38247735839, 0.260113744593, 0.675713367707, 0.128569580793, -0.0048294571607, 0.0405140554803, -0.0505400572342, -0.162882035772, -0.20255334916, -0.114699620078, 0.0368184594627, -0.00329490945751, 0.00504014039832, -0.195154716408, -0.0907404059084, -0.0240355498647, 0.14445947619, 0.00397820667842, 0.00212720925127, -0.0043132543915, 0.00427535625544, 0.00464585693357, 0.00525409457617, -0.00850668756945, 0.00104285131802, -0.00378891028161, 0.00669663492191, -0.00129773961836, -0.00279591750284, 0.00221831722394, -0.00745676058652, 0.0631533183026, 0.0146315490108, -0.0345755003718, 0.00654814558832, 0.0115678884126, 0.0628703939185, 0.159733043658, 0.072908928187, -0.120386327527, -0.00518269854133, -0.0280114803552, 0.122356085551, 0.0304146503193, 0.0371323338242, -0.170994922808, 0.309974502836, 0.00527021222958, 0.0357273961676, 0.00731434120442, 0.0310154680905, 0.0109016535539, -0.0374980736753, -0.131344710371, 0.350218950553, 0.00267048511602, 0.0916723154408, 0.0474433838165, -0.0750418954576, -0.0693663396471, -0.0424275738355, -0.12277753271, -0.0549777628812},
{-0.0478587809028, 0.0112662190446, 0.00458409683358, 0.912452264021, 0.543503287005, 1.93499176739, 0.722148758382, -0.775029181663, -0.145791575159, -0.0618599787558, -0.246792269948, -0.0927352031634, 0.0640987612746, 0.309905129491, -0.394528445385, 0.0984093315287, -0.326279347177, 0.106696038852, -0.391898206743, 0.327680833821, 0.00264696397391, 0.00526926360714, -0.00246643603166, 0.00687735712899, -0.00359908041276, 0.00352276788545, -0.0167909727076, 0.00239734933957, -0.0115009061366, 0.00262589935113, -0.00593602688605, -0.00746933766843, 0.00787567524872, -0.0121624171878, 0.31534545013, -0.100318887897, -0.069284385908, -0.0126010157529, -0.112496965886, 0.0113952703114, -0.258566252892, 0.317984327321, -0.0576985111179, -0.0145811845989, -0.141853881843, 0.0654011392684, -0.186128345392, 0.0115318688267, -0.0209859069808, -1.18573886818, 0.00317288853671, 0.170996254522, -0.170841867357, -0.0330773202674, 0.223009442822, -0.0231420977298, 0.230715003756, -0.264144233588, 0.753013325506, -0.277553958472, -0.000764706783896, -0.0156464671671, -0.082323263668, 0.091820867461, -0.0773530663029, 0.080943610214},
{-0.015977543105, -0.00989346197739, 0.00478826464211, -0.0695496436505, -0.0237670775955, 0.459550147161, -0.0111204169731, 0.204397000206, -0.029243331452, 0.0228748315757, 0.0688119215391, 0.0674619917293, 0.0811272675497, -0.0209460616479, -0.102420426581, -0.0832571509595, 0.000975430871965, 0.160102816552, -0.103468883276, 0.18920823925, 0.00218724740898, -0.00446344002768, 0.00303120532228, -0.000282713335036, 0.00100376630302, -0.00357805141811, 0.000538436129172, 0.00124133350044, 0.0060688961754, 0.000122991539142, -0.000688297192514, 0.00112771283533, -0.00300642285297, -0.00149638629269, 0.0351733207532, 0.0136988495089, 0.0608159237824, 0.0617706866692, 0.00389530821456, -0.0383304442553, 0.0115328935179, 0.0129846199507, 0.205138597022, -0.0344893589372, -0.0206161941756, -0.0232309398507, 0.0420777205275, 0.0578120294742, 0.0213817403259, 1.01060483206, 0.00811933209946, -0.0231753683222, 0.0574612132879, -0.0220507926595, -0.0514664137234, -0.0155140291043, 0.0579982010567, 0.0494485247374, -0.0715651247896, 0.614246759047, 0.0144865861265, 0.0395862136182, -0.0150795833721, -0.0385282108204, -0.00073861055849, 0.0269425660109},
{-0.0106939882529, 0.00730673607145, -0.00218593937445, -0.0510150219245, 0.0689642918956, 0.527741266365, 0.287163320824, -0.304955957291, -0.159379621852, 0.012974920692, -0.0849982382911, -0.00513564027087, -0.00821212972614, 0.0628306764311, 0.0347315251582, -0.0450149898969, -0.10932599853, 0.0750233078192, -0.159869659901, 0.0868191803141, 0.00752897506721, 0.000234294397909, -0.000441507147388, 0.00584960837149, -0.00268694440264, -0.000962453882957, -0.000197050393335, 0.00326152578608, -0.00861026050284, 0.00669695937311, 0.000810896091198, -0.00557845837058, 0.00163284741081, -0.00585482613583, 0.162717499695, -0.0448986072954, 0.0687300165564, -0.0327443804632, -0.103495764592, 0.002443280045, -0.09138484715, 0.0855428702455, -0.0942317917027, -0.00634076683684, -0.0671175046067, 0.0271015952951, -0.0730340512553, -0.0142622341735, 0.0748219130095, -0.0164439527381, 0.0141530601599, -0.119497559251, -0.0900992471117, -0.107110628512, 0.0803242095192, 0.0206988874202, 0.0501908737505, -9.64516114085e-05, 0.157721358553, -0.0140518597786, 0.630148089357, 0.0589891328766, -0.0174812439199, 0.0694321068504, -0.0757234734811, 0.00200037323996},
{0.0236084109326, 0.0190471781749, 0.00958694487645, 0.00413582752853, -0.540631006394, -0.732130134977, -0.0375876888734, -0.0964955747763, 0.00488895934405, -0.029340802458, 0.0749065711279, 0.0178469031141, -0.0983780479228, -0.00714531790626, -0.202751241207, -0.105677759889, -0.112157672182, -0.00476193348042, -0.0152533702138, 0.0361468504485, -0.00577233851756, 0.00185346602823, 0.00281070595448, -0.00664718390084, 0.00108080452864, 0.00332414610511, 0.00913096540327, -0.000352329307629, 0.00994716685804, -0.00562881079376, -0.00166442900547, 0.00193721493623, -0.000755532382594, 0.0028584196985, 0.0514249958276, 0.0194544150207, -0.0471808516541, -0.0373431631347, 0.0382390142437, 0.107805018691, 0.0939724059319, -0.0456466375447, 0.262618131362, -0.110692866171, 0.0377843559851, 0.0817191859463, 0.117287729399, 0.00505252359992, 0.0423118216921, 0.574280167352, -0.00300943348038, -0.00916256386824, -0.113746442916, 0.0706422378162, 0.0119533313456, -0.0678017390104, -0.236075300138, -0.0367326469968, -0.143469590045, -0.172142689044, 0.0594678195783, 0.582796373199, -0.109431452222, -0.104666085805, 0.124984785858, 0.00278660957802},
{0.00229412610393, -0.00655664638277, 0.0231285019047, 0.159055030164, 0.0297102433369, -0.0679868699251, -0.294610363419, -0.0144763519932, 0.0329650556828, 0.0588009253166, 0.138754729236, 0.10968714778, -0.0757762537485, 0.0240694520196, -0.235332112318, -0.0553851503704, 0.265945442091, -0.0187963528049, -0.0480693116095, 0.0179271007625, -0.00228863004327, -0.000350476734645, 0.0149008083617, -0.00397277649804, 0.00620717472273, 0.0128371088712, 0.000884610833761, 0.00396122420798, 0.0116237542741, -0.0156694830326, 0.00279311887007, 0.0144429787863, -0.00552486662389, 0.012088456661, -0.0234001629445, -0.094492943026, -0.0123469562893, -0.0263727092031, 0.107415735265, 0.0421532796056, -0.101620411655, -0.0562392812875, -0.177221321594, 0.0369770017637, 0.131436851731, -0.014620923745, 0.11513372415, 0.137792811538, 0.000586478000039, -1.31983162149, -0.0358823014053, 0.0394472771595, 0.169075813488, -0.0650250350812, -0.079967629597, 0.0944376990906, 0.117244995351, 0.153689642508, -0.149207806129, 0.344284633166, 0.156084078012, 0.181500334667, 0.892435704316, -0.0147679081698, -0.0424654128516, 0.0397086907722},
{0.0313573108888, 0.0269197289204, -0.00474013086975, 1.06187987729, -0.201067340093, -0.767968787551, 0.26688373647, -0.886574515706, -0.167997927232, -0.145191376474, -0.00513977459848, -0.0616486116975, 0.213971062105, -0.0372459007938, -0.501731466775, 0.349273557102, 0.323500899257, -0.0589970981874, -0.138712132052, -0.166761837505, -0.000748764947238, 0.00454368589062, -0.00813208419173, 0.00343590838411, 0.0101470624546, -0.00124198329415, -0.0179744654811, -0.00523034205844, -0.0234814466771, 0.00617369236499, 0.00450685233599, -0.0103732389599, 0.00341060962653, -0.00439733690456, 0.00609303192707, -0.0774218620274, -0.126120096046, -0.0579587176536, -0.0609001625361, -0.0283294417074, 0.0789340819565, 0.192440317473, -0.10847278566, -0.0390101416526, -0.0808858732685, 0.260218259804, 0.0484726672324, 0.0796555573946, 0.255911455215, -2.04289433845, 0.0061493188004, 0.374119041991, -0.17660187485, 0.0106350145469, 0.278825694204, -0.129292518441, 0.0926772156086, -0.325550459767, 0.188225735484, -0.194330292224, -0.140225444607, -0.0398026051212, 0.0268711763936, 0.711441303102, -0.0430390568609, 0.0669755391119},
{-0.00916279562953, 0.00396046788463, 0.0173630115991, -0.802522528318, -0.324511311311, 1.85392812913, -0.00449169847546, 0.118991432797, -0.393424111203, 0.0591760483944, -0.183145861723, 0.292966602304, -0.0157577078381, 0.091275768772, 0.187403526977, -0.324498105807, 0.355072186719, 0.150974394329, -0.070701370876, -0.0837691900161, -0.00412207976614, -0.00323753447529, 0.00250796883374, 0.00680931918058, -0.0016491910012, -0.00237612414962, -0.00113280545266, 0.00271299564079, 0.0186990802419, -0.0111426839009, -0.00416485282762, -0.00672823938386, 0.00951040272116, -0.00168535558798, 0.0115043639329, 0.0789451083453, 0.0306766821154, 0.0722141658145, 0.057865928451, 0.0595653345034, 0.0360463813909, -0.000381765419571, 0.0226024902029, -0.171444177905, 0.032749522023, -0.198644435612, 0.062113802543, 0.0734954650599, 0.283299712934, 0.372704131042, -0.0272747319775, -0.0624788850461, 0.0306388496186, -0.14514051786, -0.0675303174546, 0.0830491639233, 0.0273370044, -0.0120779094829, -0.258457085215, 0.338718328365, 0.0374263363206, 0.186409334437, 0.0864263445228, -0.000819285024002, 0.654789368531, 0.0440818169507},
};

/* T02: isolated analytic correction. Only the 61-float observation, our own
   causal state and the unmodified q09 action are read. No teacher at runtime. */
static double cfgF[12];
API void tune(const double*k){memcpy(cfgF,k,sizeof(cfgF));}
API int adaptive(const double*p,double*s,const double*o,double*u){
    double*a=s+3800,*k=cfgF;
    int ret=control(p,s,o,u);
    if(ret || s[0]!=NORMAL)return ret;
    double omega=o[2]*o[4]-o[1]*o[5];
    double z=fabs(o[3]+clip1(.07*omega,.16));
    for(int i=7;i>=1;i--){z+=a[21+i];a[22+i]=a[21+i];}
    a[22]=fabs(o[3]+clip1(.07*omega,.16));
    double risk=bound((z*.125-k[0])/.018,0.,1.);
    /* T03 requires a confirmed pitch excursion as well as sustained risk.
       Do not wake on an isolated high angular rate. After entry retain
       authority through recovery until the original decay completes. */
    if(k[6]>0. && a[0]==0. && fabs(o[3])<k[6])risk=0.;
    a[0]+=clip1(risk>a[0]?risk-a[0]:-a[0]*k[3],.5);
    a[19]+=1.;
    if(a[0]<.005){a[0]=0.;return APPLIED;}
    if(a[20]==0.)a[21]=a[19];
    a[20]+=1.;
    double v[65];
    memcpy(v,o,51*sizeof(double));
    v[5]+=1.;
    memcpy(v+51,u,14*sizeof(double));
    for(int i=0;i<14;i++){
        int j=i>=9?i-9:i;
        if(k[2]==1. && (j<2 || j>4))continue;
        if(k[2]==2. && (j<2 || j>3))continue;
        const double*g=feedback[i];
        double proposal=g[65];
        for(int h=0;h<65;h++)proposal+=g[h]*v[h];
        double change=a[0]*k[1]*clip1(proposal-u[i],k[4]);
        a[1+i]+=clip1(change-a[1+i],k[5]);
        u[i]+=a[1+i];
        if(k[7]>0.)u[i]=o[34+i]+clip1(u[i]-o[34+i],k[7]);
    }
    if(allocate(u))return lockout(s,10);
    inside(s,u,1.);
    return APPLIED;
}
