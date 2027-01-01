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
