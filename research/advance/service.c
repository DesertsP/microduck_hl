    /* Offline arena service. No real-world clearance is inferred. The
       caller supplies OPEN_R separately from route or get-up permission. */
    if(test && r[0]==READY_R){
        if((flags&REQUIRED)!=REQUIRED)return block_r(s,2);
        if(!stable_r(o)){r[7]=0.;r[5]=0.;}
        else{
            r[7]++;
            r[5]=ready&&moving?r[5]+1.:0.;
        }
        if(!r[11] && r[7]>=25. && (bits&OPEN_R)){
            if(s[0]!=RECOVERED||s[6]<50||!r[6])return block_r(s,32);
            double saved[16],step_count=s[3300],shield_count=s[3301];
            memcpy(saved,r,sizeof(saved));
            duck_reset(s);
            memcpy(r,saved,sizeof(saved));
            s[3300]=step_count;s[3301]=shield_count;
            r[11]=1.;
        }
        if(r[11] && r[5]>=8 && r[7]>=25)r[0]=RETURN_R;
    }
    if(test && (r[0]==ORIGINAL_R || r[0]==RETURN_R ||
                 r[0]==STOPPED_R || (r[0]==READY_R && r[11]))){
        if(!(bits&OPEN_R))return block_r(s,38);
        if(r[3] && r[0]!=READY_R)r[0]=STOPPED_R;
        int allowed=packet&&route&&(bits&PATH_R)&&!r[3]&&moving;
        if(r[0]==READY_R || r[0]==STOPPED_R || !allowed){
            o[48]=o[49]=o[50]=0.;
            r[9]=0.;
            r[12]=0.;
        }else if(r[0]==RETURN_R){
            /* A fresh velocity ramps from rest. No held mission target. */
            double f=bound((r[9]+1.)/16.,0.,1.);
            r[9]++;
            for(int j=48;j<51;j++)o[j]*=f;
        }
        /* Auditable request to the balancing controller. */
        if(r[3]&&(o[48]!=0.||o[49]!=0.||o[50]!=0.))return block_r(s,39);
        r[13]=o[48];r[14]=o[49];r[15]=o[50];
        int rc=candidate(p,s,o,u);
        if(s[0]==LOCKOUT){r[0]=BLOCKED_R;return FAULT_NO_WRITE;}
        if(s[0]==FALLEN){
            if(r[6])return block_r(s,33);
            r[0]=DOWN_R;
        }
        return rc;
    }
