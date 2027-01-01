    /* Signed lean, current velocity, and ten-sample excursion before
       the first dangerous crossing. Enforce direction and state eligibility
       independently of the hazard detector and control allocation. */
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
    a[32]=o[3];
    avg/=10.;
    if(risk<.04)a[43]=0.;
    int danger=0;
    if(moving && risk>k[0] && !a[43]){
        if(fabs(o[4])<k[8] && o[3]>-.13 && avg < -k[1] && a[31]<.32 && omega>-1.2)
            danger=1;
        else a[43]=1.;
    }
    /* Never acquire a new brake response late in a violent reversal. */
    if(braking && clock<=45. && avg>k[7] && !a[44]){
        if(fabs(o[4])<k[11] && o[3]>.06 && o[3]<.15 && fabs(omega)<1.3)
            danger=1;
        else a[44]=1.;
    }
    if(danger)a[28]=k[6]+1.;
    if(!forward && !braking)a[28]=0.;
    if(braking && clock>55. && a[28]>0. && fabs(o[3])<.04 && fabs(o[4])<.06 && fabs(omega)<.5) a[28]=0.;
    if(a[28]>0.){a[0]=1.;a[28]-=1.;}
    else a[0]*=1.-k[5];
    if(a[0]<.005){
        a[0]=0.;
        for(int j=1;j<=14;j++)a[j]=0.;
        return APPLIED;
    }
    if(a[20]==0.)a[21]=a[19];
    a[20]+=1.;
    double desired[51];
    for(int j=0;j<51;j++)desired[j]=o[j];
    if(moving && !s[590]){
        double sc=k[10];
        double cmd=.18-4.*s[160]-.18*s[161]-5.*s[168]-7.*s[167];
        desired[50]=sc*clip1(cmd,.7);
        double side=.012-1.8*s[167]-.22*s[168];
        desired[49]=sc*clip1(side,.035);
        desired[48]+=sc*(.115-.35*o[48]);
    }

