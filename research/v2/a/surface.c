    double q[51],zq[ACT_DIM],answer[14]={0};
    for(int i=0;i<51;i++){
        double v=(desired[i]-meanA[i])*invA[i];
        q[i]=clip1(v,6.);
    }
    for(int i=0;i<ACT_DIM;i++){
        zq[i]=0.;
        for(int j=0;j<51;j++)zq[i]+=q[j]*axesA[i*51+j];
    }
    int neighbors[8]={0};
    double best[8]={1e40,1e40,1e40,1e40,1e40,1e40,1e40,1e40};
    int nh=8;
    for(int i=0;i<ACT_COUNT;i++){
        double d=0.;
        for(int j=0;j<ACT_DIM;j++){
            double v=zq[j]-centresA[i*ACT_DIM+j];
            d+=v*v;
        }
        if(d>=best[nh-1])continue;
        int at=nh-1;
        while(at>0 && best[at-1]>d){
            best[at]=best[at-1];
            neighbors[at]=neighbors[at-1];
            --at;
        }
        best[at]=d;neighbors[at]=i;
    }
    double den=0.;
    for(int i=0;i<nh;i++){
        const short*w=lookupA+neighbors[i]*52*14;
        double weight=exp(-k[9]*(best[i]-best[0]));
        den+=weight;weight*=scaleA[neighbors[i]];
        for(int j=0;j<14;j++)answer[j]+=weight*(*w++);
        for(int h=0;h<51;h++){
            double v=q[h]*weight;
            for(int j=0;j<14;j++)answer[j]+=v*(*w++);
        }
    }
    for(int i=0;i<14;i++){
        double proposal=answer[i]/den;
