/* Capture cues in the body frame. No foot switches or world orientation. */
#define DIM_R 40
static void capture_r(const double *o,double *x){
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double f=clip1((l.down-r.down)*.1,1.);
    double side=(o[4]-.055*o[0])>=0.?1.:-1.;
    double p=o[3]+.055*o[1],q=(o[4]-.055*o[0])*side;
    double norm=sqrt(p*p+q*q);
    double ux=p/fmax(.04,norm),uy=q/fmax(.04,norm);
    double sh=(l.reach+r.reach-12.)*.5;
    double dx=(l.reach-r.reach)*.5;
    double toe=(l.toe+r.toe)*.5,td=(l.toe-r.toe)*.5;
    double yaw=o[2]*side;
    x[0]=norm*5.;
    x[1]=ux;
    x[2]=uy;
    x[3]=5.*(o[3]*ux+o[4]*side*uy);
    x[4]=5.*(o[3]*uy-o[4]*side*ux);
    x[5]=o[1]*ux-o[0]*side*uy;
    x[6]=o[1]*uy+o[0]*side*ux;
    x[7]=yaw*.5;
    x[8]=sh*.04;
    x[9]=f*side;
    x[10]=dx*.04*side;
    x[11]=toe*3.;
    x[12]=td*3.*side;
    x[13]=(l.down+r.down-230.)*.04;
    x[14]=fabs(l.down-r.down)*.06;
    x[15]=(l.edge+r.edge)*2.;
    x[16]=(l.edge-r.edge)*side*2.;
    x[17]=(o[7]+o[16])*side*4.;
    x[18]=(o[7]-o[16])*4.;
    x[19]=(o[9]+o[18])*side*2.;
    x[20]=(o[9]-o[18])*2.;
    x[21]=(o[21]+o[30])*side*.25;
    x[22]=(o[21]-o[30])*.25;
    x[23]=(o[22]+o[31])*side*.15;
    x[24]=(o[22]-o[31])*.15;
    x[25]=(o[23]+o[32])*side*.15;
    x[26]=(o[23]-o[32])*.15;
    x[27]=(o[24]+o[33])*side*.15;
    x[28]=(o[24]-o[33])*.15;
    x[29]=o[48]*4.;
    x[30]=o[49]*side*8.;
    x[31]=o[50]*side;
    for(int j=0;j<4;j++){
        double a=o[35+j]-o[7+j],b=o[44+j]-o[16+j];
        x[32+2*j]=(a+b)*side*3.;
        x[33+2*j]=(a-b)*3.;
    }
    for(int j=0;j<DIM_R;j++)x[j]=clip1(x[j],3.);
}
static void history_r(const double *o,double *a,double *x){
    capture_r(o,x);
    for(int j=0;j<DIM_R;j++){
        x[j+DIM_R]=a[j];
        a[j]+=.42*(x[j]-a[j]);
    }
}
