/* Bounded slow trim of resting leg loads and common pitch.
   Only filtered onboard measurements drive the adjustment. */
static void relief(const double*p,double*s,const double*o,double*u){
    hold(p,s,o,u);
    double speed=o[0]*o[0]+o[1]*o[1]+o[2]*o[2];
    double err[4];
    err[0]=.5*(o[7]-o[16])+p[27]-p[0];
    err[1]=.5*(o[6]-o[15])+p[28]-p[19];
    err[2]=.5*(o[10]-o[19])+p[29]-p[3];
    err[3]=o[3]-p[30];
    if(s[4]>44. && speed<.02 && fabs(o[3])<.09 && fabs(o[4])<.09){
        for(int i=0;i<4;i++){
            double v=clip1(err[i],.075);
            s[32+i]+=p[31]*(v-s[32+i]);
        }
    }
    double offset=clip1(s[32]*p[32],.045);
    double toe=clip1(s[33]*p[33],.045);
    double ankle=clip1(s[34]*p[34]+s[35]*p[35],.075);
    double head=clip1(s[35]*p[36],.14);
    u[1]+=offset;u[10]-=offset;
    u[0]+=toe;u[9]-=toe;
    u[4]+=ankle;u[13]-=ankle;
    u[5]+=head;
}
