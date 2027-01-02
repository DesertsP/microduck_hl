/* Offline only. Upper bound and closed-loop label generator. */
typedef int (*Mentor)(const double*,double*,const double*,double*);
static Mentor guide;
static double options[16];
API void setup(Mentor m,const double*cfg){
    guide=m;
    for(int j=0;j<16;j++)options[j]=cfg[j];
}
API int candidate(const double*p,double*s,const double*o,double*u){
    int rc=adaptive(p,s,o,u);
    if(rc||s[0]!=NORMAL)return rc;
    double *a=s+3300;
    double ax=o[3]+options[1]*o[1],ay=o[4]-options[1]*o[0];
    double risk=sqrt(ax*ax+ay*ay);
    if(risk>options[0] && (o[3]*o[3]+o[4]*o[4])>options[2]*options[2]){
        a[2]=options[3];a[3]=0;
    }
    if(a[2]<=0.)return rc;
    double v[14],obs[61];
    for(int i=0;i<61;i++)obs[i]=o[i];
    for(int j=48;j<51;j++)obs[j]*=options[5];
    if(guide(p,s,obs,v))return lockout(s,10);
    double w=bound(a[2]/10.,0.,1.);
    for(int j=0;j<14;j++){
        double z=v[j];
        if(options[6] && j>=5&&j<=8)z=u[j];
        double aim=u[j]+w*(z-u[j]);
        u[j]=o[34+j]+clip1(aim-o[34+j],options[4]);
    }
    a[0]++;a[2]--;a[3]++;
    if(allocate(u))return lockout(s,10);
    inside(s,u,1.);
    return rc;
}
