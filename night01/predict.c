/* Dead reckoning from angular rate and gravity in body coordinates.
   Constant design horizon (seconds), never use injected timing information.
   s[104:124] is local to the steering regulator. */
static void forecast(const double*o,double tau,double dtq,double*v){
    for(int i=0;i<61;i++)v[i]=o[i];
    double d[3]={o[2]*o[4]-o[1]*o[5],o[0]*o[5]-o[2]*o[3],o[1]*o[3]-o[0]*o[4]};
    for(int j=0;j<3;j++){
        double h=d[j]*tau;
        if(h>.05)h=.05;if(h<-.05)h=-.05;
        v[3+j]+=h;
    }
    for(int j=0;j<14;j++){
        double h=o[j+20]*dtq;
        if(h>.055)h=.055;if(h<-.055)h=-.055;
        v[6+j]+=h;
    }
}
static int guarded_turn(const double*p,double*s,const double*o,double*u){
    double*x=s+104;
    int move=fabs(o[48])>.02||fabs(o[49])>.02||fabs(o[50])>.06;
    double v[61],future[61];
    forecast(o,.043,.012,future);
    double a=future[3],b=future[4];
    double mag=sqrt(a*a+b*b);
    double lean=o[3]*(a-o[3])+o[4]*(b-o[4]);
    double risk=(mag-p[28])*26.;
    if(risk>1.)risk=1.;if(risk<0.)risk=0.;
    if(lean<0.)risk*=.4;
    x[0]=move?x[0]+1.:0.;
    x[1]=move?0.:x[1]+1.;
    if(move)x[2]=1.;
    if(!x[2])return steer(p,s,o,u);
    double knees=future[9]+future[18];
    double phase=fabs(knees);
    if(phase>.5)phase=.5;
    double region=p[29]+(1.-p[29])*risk;
    forecast(o,p[26]*region,p[27]*region,v);
    if(risk>.05)x[7]+=1.;
    if(move && o[48]<-.03 && x[0]<42. && p[30]>0.){
        if(phase>.20)x[3]=1.;
        /* Reweight when the first transfer is weak or the trunk falls back. */
        double back=(-a-.035)*16.;
        if(back>1.)back=1.;if(back<0.)back=0.;
        if(!x[3] && x[0]>16. && x[0]<30. && back<.5)back=.5;
        double f=p[30]*back;
        v[48]*=1.-f;v[49]*=1.-f;
        if(!x[3] && x[0]>16. && x[0]<29.)v[49]+=p[31];
        if(f>.01)x[8]+=1.;
    }
    if(move){
        x[4]=o[48];x[5]=o[49];x[6]=o[50];
        x[9]=0.;
    }else{
        x[3]=0.;
        if(x[1]==1.){
            double t=p[32]*phase*2.+p[33]*risk;
            if(t>9.)t=9.;
            x[9]=(int)(t+.5);x[10]=x[9];
        }
        if(x[9]>.5){
            double f=x[9]/(x[10]+1.);
            v[48]=f*x[4]*.68;v[49]=f*x[5]*.68;v[50]=f*x[6]*.68;
            x[9]-=1.;
            x[11]+=1.;
        }
        /* One brief corrective placement. Keep regular braking and the
           measured stop deadline in force, even when an extra step is taken. */
        if(p[34]>.0 && x[1]>4. && x[1]<32. && x[12]==0. && mag>p[35] && lean>0.){
            x[12]=p[34];x[13]=a;x[14]=b;x[15]+=1.;
        }
        if(x[12]>0.){
            v[48]=bound(1.35*x[13],-.11,.11);
            v[49]=bound(1.2*x[14],-.075,.075);
            x[12]-=1.;
            if(x[12]<.5)x[12]=-1.;
        }
    }
    if(move)x[12]=0.;
    int status=steer(p,s,v,u);
    if(status)return status;
    if(!move && x[1]<48. && p[36]!=0.){
        double f=p[36]*risk;
        double e=a*f;
        double roll=b*f;
        double hip=clip1(p[37]*e,.07);
        double knee=clip1(p[38]*e,.06);
        double ankle=clip1(p[39]*e,.09);
        double neck=clip1(p[40]*e,.08);
        double side=clip1(p[41]*roll,.06);
        u[2]+=hip;u[11]-=hip;u[3]+=knee;u[12]-=knee;
        u[4]+=ankle;u[13]-=ankle;u[5]+=neck;u[1]+=side;u[10]+=side;
    }
    for(int i=0;i<14;i++){
        double dv=u[i]-o[34+i];
        if(dv>p[2])u[i]=o[34+i]+p[2];
        if(dv< -p[2])u[i]=o[34+i]-p[2];
    }
    return allocate(u);
}
