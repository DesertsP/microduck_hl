/* A region contains a constant term and feedback gains on sensor deviations,
 * previous raw targets and desired velocities. No absolute time or pose. */
static const float *region_b;
static int count_b;
static double knob_b[64];
API void set_b(int n,const float*r,const double*k){
    count_b=n;region_b=r;memcpy(knob_b,k,sizeof(knob_b));
}
static void feedback_b(const double*x,double*u,const double*k){
    float v[52],dist[13];
    int ix[13],h=(int)k[1]+(k[2]<0.);
    for(int j=0;j<51;j++)v[j]=(float)bound(x[j]*region_b[j],-3.,3.);
    v[51]=0;
    for(int j=0;j<h;j++){ix[j]=0;dist[j]=1.e30f;}
    const float*m=region_b+51;
    for(int j=0;j<count_b;j++,m+=51){
        float a=0,b=0,c=0,d=0;
        for(int i=0;i<48;i+=4){
            float f=v[i]-m[i],g=v[i+1]-m[i+1],l=v[i+2]-m[i+2],r=v[i+3]-m[i+3];
            a+=f*f;b+=g*g;c+=l*l;d+=r*r;
        }
        float t=(a+b)+(c+d);
        for(int i=48;i<51;i++){float e=v[i]-m[i];t+=e*e;}
        if(t>=dist[h-1])continue;
        int i=h-1;
        while(i && t<dist[i-1]){dist[i]=dist[i-1];ix[i]=ix[i-1];i--;}
        dist[i]=t;ix[i]=j;
    }
    if(k[2]<0.)h--;
    for(int i=0;i<14;i++)u[i]=0.;
    double sum=0.;
    for(int j=0;j<h;j++){
        const float*w=m+728*ix[j];
        double weight=k[2]<0.?pow(fmax(0.,(dist[h]-dist[j])/fmax(1.e-10,dist[h]-dist[0])),-k[2]):exp((dist[0]-dist[j])/k[2]);
        if(j==0)weight=1.;
        sum+=weight;
        double z[14];
        for(int i=0;i<14;i++)z[i]=w[i];
        for(int f=0;f<51;f++){
            w+=14;
            for(int i=0;i<14;i++)z[i]+=x[f]*w[i];
        }
        for(int i=0;i<14;i++)u[i]+=weight*z[i];
    }
    for(int i=0;i<14;i++)u[i]/=sum;
}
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
    if(k[33]){
        amp*=bound(1.+k[34]*h[7]+k[35]*(1.-h[7])+
                    k[36]*fmin(1.,fabs(o[50]))+k[37]*fmin(1.,fabs(o[49])*8.),0.,2.3);
        support=bound(support+k[38]*(load-support),0.,1.);
        ex+=k[39]*o[1]+k[40]*o[3];ey-=k[41]*o[0]-k[42]*o[4];
    }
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

API int candidate(const double*p,double*s,const double*o,double*u){
    const double*k=knob_b;
    double*a=s+3200,x[51];
    memcpy(x,o,sizeof(x));
    double tilt=hypot(o[3],o[4]);
    double risk=hypot(o[3]+k[7]*o[1],o[4]-k[7]*o[0]);
    if(k[0]>0. && !a[1] && risk<k[6])return adaptive(p,s,o,u);
    int ret=detect(s,o,HEALTH);
    if(ret||s[0]!=NORMAL)return ret;
    if(!a[1] && k[0]>0.){memcpy(a+8,o+34,14*sizeof(double));a[0]=1.;}
    a[1]=1.;
    if(risk>k[6]){a[2]=1.;s[3300]++;}
    else a[2]*=k[8];
    for(int i=0;i<14;i++)x[34+i]=a[8+i];
    double factor=k[3]*(1.-a[2]*k[9]);
    for(int i=48;i<51;i++)x[i]*=factor;
    /* Ratios depend only on live velocity intent. Adapt after imbalance. */
    if(fabs(o[50])>.06){
        x[48]*=1.+k[10];x[49]*=1.+k[11];x[50]*=1.+k[12];
    }else if(fabs(o[49])>.02){
        x[49]*=1.+k[13];x[48]+=k[14];x[50]+=k[15];
    }else if(fabs(o[48])>.02){
        x[48]*=1.+(o[48]<0.?k[16]:o[48]>.24?k[17]:k[18]);
        x[50]+=o[48]<0.?k[19]:k[20];
    }
    double b=bound((risk-.06)/.16,0.,1.);
    x[0]*=1.+k[21]*b;x[1]*=1.+k[22]*b;
    x[3]*=1.+k[23]*b;x[4]*=1.+k[24]*b;
    x[3]+=k[25]*o[1]*b;
    x[4]-=k[26]*o[0]*b;
    for(int j=0;j<14;j++)x[20+j]*=1.+b*k[27];
    /* Bound velocity changes used only to recruit a corrective step.
       Never decode the disturbance magnitude or use the simulator clock. */
    if(k[33]){
        double front=o[3]+.045*o[1],side=o[4]-.045*o[0];
        double gain=bound((risk-.082)*6.,0.,1.);
        x[48]+=gain*clip1(k[43]*front,.165);
        x[49]+=gain*clip1(k[44]*side,.135);
        x[2]*=1.+gain*k[45];
        for(int i=0;i<14;i++)x[34+i]+=gain*k[46]*(o[i+34]-x[34+i]);
    }
    feedback_b(x,u,k);
    for(int j=0;j<14;j++){
        a[8+j]=(double)(float)clip1(u[j],3.);
        double alpha=(j>=5&&j<=8)?k[4]+b*k[28]:k[5]+b*k[29];
        u[j]=a[0]?alpha*a[8+j]+(1.-alpha)*o[34+j]:a[8+j];
    }
    if(k[30]||k[31]||k[32])gait_c(s,o,u,k,risk);
    a[0]+=1.;
    return APPLIED;
}






