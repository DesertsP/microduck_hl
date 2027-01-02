    /* Very slow reverse requests fall inside the learned gait's
       no-step range. Retain RR01 for that operating range. A renewed
       loss of balance hands ownership back to the full feedback policy. */
    double *precision=s+3683;
    double demand=hypot(o[48],o[49])+.04*fabs(o[50]);
    double balance=hypot(o[3]+.045*o[1],o[4]-.045*o[0]);
    if(s[0]==NORMAL && !precision[0] && !s[3606] && o[48]<-.001 &&
       demand<.14 && balance<.105)precision[0]=1.;
    if(precision[0]==1.){
        if(balance<PRECISE_TILT && demand<.205 && s[0]==NORMAL){
            return adaptive(p,s,o,u);
        }
        precision[0]=2.;
        memset(s+3100,0,200*sizeof(double));
        memcpy(s+3208,o+34,14*sizeof(double));
        s[3200]=1.;
    }
