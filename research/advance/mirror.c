/* Reflect roll, yaw and lateral translation, then unreflect the
   resulting correction. Mirrored leg axes have opposing signs. */
static void flip_leg(const double*in,double*out){
    for(int i=0;i<5;i++){out[i]=-in[i+9];out[i+9]=-in[i];}
    out[5]=in[5];out[6]=in[6];out[7]=-in[7];out[8]=-in[8];
}
static void mirror_d(const double*o,const double*x,double*u,const double*k){
    double roll=o[4]-.05*o[0],pitch=o[3]+.05*o[1];
    double tilt=hypot(roll,pitch);
    double gate=bound((tilt-k[58])/.09,0.,1.);
    if(gate<=0.)return;
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double stance=tanh(.165*(l.down-r.down));
    double offset=tanh(roll*12.);
    double gain=gate*bound(k[57]+k[59]*stance+k[60]*offset,-.2,1.);
    if(fabs(gain)<.001)return;
    double a[51],b[14],v[14];
    memcpy(a,x,sizeof(a));
    a[0]*=-1.;a[2]*=-1.;a[4]*=-1.;
    for(int i=6;i<48;i+=14)flip_leg(x+i,a+i);
    a[49]*=-1.;a[50]*=-1.;
    feedback_b(a,b,k);
    flip_leg(b,v);
    for(int j=0;j<14;j++)u[j]+=gain*(v[j]-u[j]);
}
