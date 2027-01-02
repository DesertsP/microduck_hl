/* G37 owns the guard and normal command. During a rescue we interpolate
 * to a weighted local regulator, then hand the target back gradually. */
static int save_r(const double*p,double*s,const double*o,double*u,const double*k){
    int rc=adaptive(p,s,o,u);
    if(rc || s[0]!=NORMAL)return rc;
    double *a=s+3300,x[80];
    history_r(o,a+32,x);
    double tilt=sqrt(o[3]*o[3]+o[4]*o[4]);
    double level=x[0]*.2;
    int observed=level>.11&&tilt>.055;
    if(fabs(o[48])>.02||fabs(o[49])>.02||fabs(o[50])>.06)a[12]=1.;
    int idle=a[12]<.5;
    double features[176];
    project_r(o,x,a+76,features);
    double m=observed?margin_r(x):-50.;
    double vote=-50.;
    if(observed && (idle||m>k[0])){
        vote=veto_r(x);
        if(!idle)vote+=k[22]*(advance_r(features)-vote);
    }
    a[4]=m;a[5]=vote;
    /* The measured false alarm envelope differs by fall direction. */
    int sector=x[1]>.924?0:x[1]>.383?1:x[1]>-.383?2:x[1]>-.924?3:4;
    double threshold=k[1]+k[14+sector];
    if(!a[2] && (idle?vote>k[23]:(m>k[0] && vote>threshold)) && tilt>k[2]){
        a[11]=sector;
        a[2]=k[3];a[3]=0.;
        a[6]=m;a[7]=level;
        a[9]=x[1];a[10]=x[2];
    }
    if(a[2]<=0.)return rc;
    double v[14],obs[61];
    memcpy(obs,o,sizeof(obs));
    for(int i=48;i<51;i++)obs[i]*=(a[11]==2.?0.:k[5]);
    emergency(obs,v);
    int fore=a[11]==0.||a[11]==4.;
    double weight=bound(a[2]/10.,0.,1.)*(idle?1.05:fore?k[19]:k[7]);
    double lead=bound((10.-a[3])*.125,0.,1.);
    double phase=clip1(x[9],1.);
    double sy=(o[4]-.055*o[0])>=0.?1.:-1.;
    for(int j=0;j<14;j++){
        int d=j<5?1:-1;
        int axis=j>=9?j-9:j;
        double z=v[j];
        if(j>=5&&j<=8)z=u[j]+(1.-k[6])*(z-u[j]);
        else{
            double swing=.5*(1.-phase*d*sy);
            double delta=lead*(k[8]+k[9]*(swing-.5));
            if(axis==2||axis==3||axis==4){
                double flex=k[10]*swing*lead;
                z+=d*flex*(axis==3?1.:.5);
                if(axis==2)z-=d*lead*swing*k[11]*x[1];
                if(axis==4)z+=d*lead*swing*k[11]*x[1];
            }
            if(axis==1)z+=lead*swing*k[12]*x[2]*sy;
            z+=(z-u[j])*delta;
            z+=(idle?.34:fore?k[20]:a[11]==2.?k[21]:k[13])*(z-o[34+j]);
        }
        double aim=u[j]+weight*(z-u[j]);
        u[j]=o[34+j]+clip1(aim-o[34+j],k[4]);
    }
    a[0]++;a[2]--;a[3]++;
    if(allocate(u))return lockout(s,10);
    inside(s,u,1.);
    return rc;
}


