/* Detect sustained excitation with a bounded model of future pitch. */
static int trendA(double*a,const double*o,double*p){
    double omega=o[2]*o[4]-o[1]*o[5];
    double z=o[3]+clip1(.07*omega,.3);
    for(int i=5;i>=1;i--){z+=a[21+i];a[22+i]=a[21+i];}
    a[22]=o[3]+clip1(.07*omega,.3);
    a[19]+=1.;
    int forward=o[48]>.025 && fabs(o[49])<=.08 && fabs(o[50])<1.9;
    int rest=fabs(o[48])<=.02 && fabs(o[49])<=.02 && fabs(o[50])<=.06;
    if(forward){
        a[29]=a[30]>0.?1.:a[29]+1.;
        a[30]=0.;
        a[31]=fabs(o[50]);
        a[44]=0.;
        a[45]=o[48];
    }else if(rest){
        a[30]+=1.;
    }else{
        a[29]=a[30]=0.;
        a[44]=1.;
    }
    double clock=a[30];
    int moving=a[29]>=20. && forward;
    int braking=a[29]>=20. && rest && clock<=100.;
    double risk=-z/6.,avg=o[3];
    for(int i=9;i>=1;i--){avg+=a[31+i];a[32+i]=a[31+i];}
    a[32]=o[3]; avg/=10.;
    double tilt=sqrt(o[3]*o[3]+o[4]*o[4]);
    a[46]=fmax(.986*a[46],tilt);
    p[0]=moving; p[1]=braking; p[2]=clock;
    p[3]=risk; p[4]=avg; p[5]=omega; p[6]=a[46]; p[7]=a[31];
    p[8]=forward; p[9]=a[45];
    return (moving && risk>.079 && a[31]<.32) ||
           (braking && avg>.051 && clock<=45);
}

