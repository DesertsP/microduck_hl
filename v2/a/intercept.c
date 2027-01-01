    double body[200],tr[10];
    observeA(a,o,body);
    int eligible=trendA(a,o,tr);
    double omega=tr[5],clock=tr[2];
    int moving=(int)tr[0],braking=(int)tr[1],forward=(int)tr[8];
    int danger=0;
    if(eligible && tr[6]<k[8] && fabs(o[4])<.126){
        if(moving && tr[3]>k[1] && tr[4]<-.02 && o[3]>-.137 && omega>-1.4){
            if(forecastA(body,driveA)>k[0])danger=1;
        }
        if(braking && tr[4]>k[11] && o[3]>.035 && o[3]<.15 && fabs(omega)<1.3){
            if(forecastA(body,brakeA)>k[7])danger=2;
        }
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

