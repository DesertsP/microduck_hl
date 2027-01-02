/* Normalized interpolation of the four closest piecewise linear laws.
   Observation, actuator history and action clock only. */
static void local_affine(const double *w,const double *x,int t,double *out,double power){
    const double *scale=w+600;
    int n=(int)w[t*2+1],first=(int)w[t*2];
    double dist[4]={1e100,1e100,1e100,1e100};
    const double* region[4];
    for(int k=0;k<n;k++){
        const double* row=w+648+(first+k)*734;
        double d=.01;
        for(int j=0;j<48;j++){
            double r=x[j]-row[j];d+=r*r*scale[j];
        }
        if(d>=dist[3])continue;
        int b=3;
        while(b>0&&d<dist[b-1]){
            dist[b]=dist[b-1];region[b]=region[b-1];b--;
        }
        region[b]=row;dist[b]=d;
    }
    double total=0.;
    for(int i=0;i<14;i++)out[i]=0.;
    for(int k=0;k<4;k++){
        const double* row=region[k];
        double z=pow(dist[0]/dist[k],power);
        total+=z;
        double a[14];
        for(int i=0;i<14;i++)a[i]=row[48+i];
        for(int j=0;j<48;j++){
            double h=x[j]-row[j];
            for(int i=0;i<14;i++)a[i]+=h*row[62+14*j+i];
        }
        for(int i=0;i<14;i++)out[i]+=z*a[i];
    }
    for(int i=0;i<14;i++)out[i]/=total;
}
static int student(const double*p,double*s,const double*o,double*u,int flags,int slot){
    int t=s[900]?(int)s[901]:-50;
    int rc=duck_action(p,s,o,u,flags,slot);
    if(rc||slot!=SITSTAND||t<0||t>=300)return rc;
    double x[48],raw[14];
    for(int j=0;j<48;j++)x[j]=o[j];
    for(int i=0;i<14;i++)if(t>0)x[34+i]+=params[4]*(s[1600+i]-o[34+i]);
    double mix=params[t<100?0:t<125?1:t<165?2:3];
    if(mix<=0.){
        for(int i=0;i<14;i++)s[1600+i]=u[i];
        return rc;
    }
    local_affine(weights,x,t,raw,params[7]);
    for(int i=0;i<14;i++){
        double r=clip1(raw[i],2.55);
        double a=i>=5&&i<=8?.5:.7;
        double desired=o[34+i]+a*(r-o[34+i]);
        double z=clip1(desired-u[i],params[5]);
        s[1600+i]=u[i]+mix*(r-u[i]);
        u[i]+=mix*z*((i>=5&&i<=8)?params[6]:1.);
    }
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
