    /* State gate using only recent forward motion and the following stop.
       Detect a backward excursion, or sustained forward lean during braking.
       Reject new acquisition on discontinuous gyro spikes. */
    double omega=o[2]*o[4]-o[1]*o[5];
    double z=o[3]+clip1(.07*omega,.3);
    for(int i=5;i>=1;i--){z+=a[21+i];a[22+i]=a[21+i];}
    a[22]=o[3]+clip1(.07*omega,.3);
    a[19]+=1.;
    double forward=o[48]>.025 && fabs(o[49])<=.08 && fabs(o[50])<1.9;
    double rest=fabs(o[48])<=.02 && fabs(o[49])<=.02 && fabs(o[50])<=.06;
    if(forward){
        a[29]=a[30]>0.?1.:a[29]+1.;
        a[30]=0.;
        a[31]=fabs(o[50]);
    }else if(rest){
        a[30]+=1.;
    }else{
        a[29]=a[30]=0.;
    }
    double clock=a[30];
    double moving=a[29]>=20. && forward;
    double braking=a[29]>=20. && rest && clock<=70.;
    double risk=-z/6.;
    double avg=o[3];
    for(int i=9;i>=1;i--){avg+=a[31+i];a[32+i]=a[31+i];}
    a[32]=o[3];
    avg/=10.;
    if(risk<.04)a[43]=0.;
    int danger=0;
    if(moving && risk>k[0] && !a[43]){
        if(fabs(o[4])<k[8] && omega>-k[10] && o[3]>-.125 && a[31]<.32)
            danger=1;
        else a[43]=1.;
    }
    if(braking && ((avg>k[1] && clock<=50.) || (risk>k[7] && fabs(o[4])<k[8] && o[3]>-.125)))danger=1;
    if(danger)a[28]=k[6]+1.;
    if(!forward && !braking)a[28]=0.;
    if(a[28]>0.){a[0]=1.;a[28]-=1.;}
    else a[0]*=1.-k[5];
    if(a[0]<.005){
        a[0]=0.;
        for(int i=1;i<=14;i++)a[i]=0.;
        return APPLIED;
    }
    if(a[20]==0.)a[21]=a[19];
    a[20]+=1.;

