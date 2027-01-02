/* Local state feedback. Coefficients were fit offline at matched teacher/student
   inputs. Only current sensor data and causal output history enter. */
static void forward_law(const double*o,double*v,const double *raw,int table){
    double h[4]={o[3]/.105,o[1]/1.4,o[4]/.1,(o[9]-o[18])/.42};
    double weights_b[24],sum=0.;
    for(int k=0;k<24;k++){
        const double*r=brake_affine[table][k];double d=0.;
        for(int j=0;j<4;j++){double x=clip1(h[j],5.)-r[j]; d+=x*x;}
        weights_b[k]=exp(-.65*d);sum+=weights_b[k];
    }
    for(int j=0;j<14;j++)v[j]=0.;
    for(int k=0;k<24;k++){
        double w=weights_b[k]/sum;
        if(w<.0001)continue;
        const double*r=brake_affine[table][k]+4;
        for(int i=0;i<49;i++){
            double x=w*(i==0?1.:(i<=34?o[i-1]:raw[i-35]));
            for(int j=0;j<14;j++)v[j]+=x*r[14*i+j];
        }
    }
}
static int reshape(const double*p,double*s,const double*o,double*u,const double*k,int seat,int t){
    double*b=s+1870;
    if(t<k[0] || k[3]<=0.)return 0;
    double risk=o[3]+k[1]*clip1(o[1],3.);
    b[0]=fmax(risk,k[7]*b[0]);
    double gain=bound((b[0]-k[2])/k[4],0.,1.);
    double grad=bound((t-k[0]+1.)/k[9],0.,1.);
    double w=grad*(k[5]+(k[3]-k[5])*gain);
    if(!seat)w*=bound((k[10]-t)/6.,0.,1.);
    if(k[11]>0.)w*=bound((o[3]+.14)/.1,0.,1.)*bound((.34-fabs(o[4]))/.12,0.,1.);
    if(w<.0001 || o[5]>-.72){b[1]=0.;return 0;}
    double raw[14],traj[14];
    for(int i=0;i<14;i++)raw[i]=b[1]?o[34+i]+k[8]*(b[2+i]-o[34+i]):o[34+i];
    forward_law(o,traj,raw,(int)k[6]);
    b[1]=1.;
    for(int i=0;i<14;i++){
        double prev=o[34+i];
        double alpha=(i>=5 && i<=8)?.5:.7;
        double z=prev+alpha*(traj[i]-prev);
        double amp=w*((i>=5 && i<=8)?k[12]:1.);
        b[2+i]=prev+clip1(amp*(traj[i]-prev),.9);
        u[i]=prev+clip1(u[i]+amp*(z-u[i])-prev,k[13]);
    }
    if(seat){
        const double*q=p+(int)p[(int)p[5]];
        if(bounded_motion(q,o,u))return lockout(s,18);
        inside(s,u,q[5]);
    }else{
        for(int i=0;i<14;i++)u[i]=o[34+i]+clip1(u[i]-o[34+i],p[164]);
        if(allocate(u))return lockout(s,35);
        inside(s,u,1.);
    }
    return 0;
}
API int brake_transfer(const double *seat,double *walk){
    if(!seat||!walk||seat==walk||seat[1860]!=300.||walk[1860]!=0.||seat[0]==LOCKOUT||!seat[902]||br[17]<=0.)return 0;
    walk[1860]=1.;
    walk[1870]=seat[1870];
    return 1;
}
API int duck_action(const double*p,double*s,const double*o,double*u,int flags,int slot){
    int t=s[900]?(int)s[901]:-50;
    int rc=brake_parent_action(p,s,o,u,flags,slot);
    if(rc || slot!=SITSTAND || t<100 || t>=300)return rc;
    s[1860]=t+1.;
    return reshape(p,s,o,u,br,1,t-100);
}
API int candidate(const double*p,double*s,const double*o,double*u){
    int rc=brake_parent_walk(p,s,o,u);
    if(rc||s[0]!=NORMAL||s[1860]<=0.)return rc;
    int age=(int)s[1860]-1;
    if(age>=br[24] || fabs(o[48])+fabs(o[49])+fabs(o[50])>1.e-6){
        s[1860]=0.;return rc;
    }
    s[1860]++;
    return reshape(p,s,o,u,br+14,0,age);
}
