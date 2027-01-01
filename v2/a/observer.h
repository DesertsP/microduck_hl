/* Time-domain state observer. Track joint following error, body acceleration,
   leg asymmetry and recent posture with fast/slow bounded-history moments.
   a[50:210] 2 rates x 2 moments x 40 features
   a[210:244] previous IMU and joint readings. No contact bits or time flags.
   Input x is 200 values: current observation then both moments at both rates. */
static void observeA(double*a,const double*o,double*x){
    double rate=o[2]*o[4]-o[1]*o[5];
    const double*prev=a[244]?a+210:o;
    double e[14],v[14],dv[14];
    for(int i=0;i<14;i++){
        e[i]=fabs(o[6+i]-o[34+i]);
        v[i]=fabs(o[20+i]);
        dv[i]=fabs(o[20+i]-prev[20+i]);
    }
    x[0]=o[3]; x[1]=rate; x[2]=fabs(o[4]);
    x[3]=fabs(o[0]); x[4]=fabs(o[2]); x[5]=fabs(o[3]); x[6]=fabs(rate);
    x[7]=fabs(o[9]+o[18]); x[8]=fabs(o[8]+o[17]); x[9]=fabs(o[10]+o[19]);
    x[10]=o[8]-o[17]; x[11]=o[9]-o[18]; x[12]=o[10]-o[19];
    x[13]=e[2]+e[3]+e[4]+e[11]+e[12]+e[13];
    x[14]=e[0]+e[1]+e[9]+e[10];
    x[15]=v[2]+v[3]+v[4]+v[11]+v[12]+v[13];
    x[16]=v[0]+v[1]+v[9]+v[10];
    x[17]=o[48]; x[18]=fabs(o[50]); x[19]=fabs(o[3]+rate*.12);
    x[20]=fabs(o[0]-prev[0]); x[21]=fabs(o[1]-prev[1]); x[22]=fabs(o[2]-prev[2]);
    x[23]=fabs(o[3]-prev[3]); x[24]=fabs(o[4]-prev[4]);
    x[25]=e[0]+e[9]; x[26]=e[3]+e[12]; x[27]=e[4]+e[13];
    x[28]=v[0]+v[9]; x[29]=v[3]+v[12]; x[30]=v[4]+v[13];
    x[31]=dv[0]+dv[9]; x[32]=dv[3]+dv[12]; x[33]=dv[4]+dv[13];
    x[34]=dv[2]+dv[11]; x[35]=dv[1]+dv[10];
    x[36]=fabs(o[6]+o[15]); x[37]=fabs(o[7]-o[16]);
    x[38]=fabs(o[34]-o[43]); x[39]=fabs(o[35]-o[44]);
    for(int i=0;i<160;i++){
        double f=x[i%40]; if(i%80>=40)f*=f;
        a[50+i]+=(i>=80?.055:.28)*(f-a[50+i]);
        x[40+i]=a[50+i];
    }
    for(int j=0;j<34;j++)a[210+j]=o[j];
    a[244]=1.;
}
static double forecastA(const double*x,const double*b){
    double v=b[200];
    for(int i=0;i<200;i++)v+=x[i]*b[i];
    return v;
}

