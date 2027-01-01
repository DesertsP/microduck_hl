/* Local filtered feedback around the development teacher, no model at runtime. */
static int assist(const double*p,double*s,int t,const double*o,double*u){
    if(!gains[5])return APPLIED;
    int j=t-100,rc=v5(p,s,t,o,u);
    if(rc||gains[5]<0||j<20||j>=90)return rc;
    if(j==20){
        const double l[14]={-7.18,0,39.35,-25.18,8.61,-28.07,11.77,0,0,7.18,0,-39.35,25.18,-8.61};
        double x=132.06*o[3]-6.41;
        for(int i=0;i<14;i++)x+=l[i]*o[6+i];
        s[920]=x< -gains[0]||x>gains[1];
    }
    if(!s[920]||j>=gains[2]+10)return rc;
    int k=j-20;
    double blend=gains[3]*bound((gains[2]+10.-j)/10.,0.,1.);
    for(int i=0;i<14;i++){
        double d=0.;
        for(int h=0;h<48;h++)d+=(o[h]-center6[k][h])*gain6[k][h][i];
        double a=ref6[k][i]+clip1(d*gains[4],1.);
        if(!valid_number(a))return lockout(s,18);
        u[i]+=blend*clip1(a-u[i],gains[5]);
    }
    s[984]++;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
