/* Shared inertial feedback in all tasks. Inputs are sensor channels only. */
static void pressure(const double*o,double*u,double scale){
    double pitch=clip1(o[3]+F[10]*o[1],.36);
    double side=clip1(o[4]-F[10]*o[0],.36);
    double p=scale*(pitch>0.?F[11]:F[12])*pitch;
    for(int j=0;j<=9;j+=9){
        double sign=j?-1.:1.;
        u[j+2]+=sign*p;
        u[j+3]+=sign*p*F[13];
        u[j+4]+=sign*p*F[14];
        u[j+1]+=scale*side*F[15];
    }
    u[5]+=scale*F[16]*pitch;
}
