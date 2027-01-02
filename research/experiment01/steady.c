/* Additional damping as the legs settle after a stop request.
   Both gravity and rate are filtered onboard signals. */
API int control(const double*p,double*s,const double*o,double*u){
    int walk=o[48]>.05;
    double v[61];
    for(int i=0;i<61;i++)v[i]=o[i];
    if(walk && p[63]>0.){
        double w=(34.-s[2])/15.;
        if(w>1.)w=1.;
        if(w<0.)w=0.;
        if(p[63]>o[48])v[48]+=w*(p[63]-o[48]);
    }
    int result=primary(p,s,v,u);
    if(result)return result;
    s[200]+=.31*(o[3]-s[200]);
    s[201]+=.31*(o[1]-s[201]);
    if(!walk && s[5]){
        double blend=(s[3]-p[60])*.1;
        if(blend<0.)blend=0.;
        if(blend>1.)blend=1.;
        double pitch=dead(s[200],p[91]);
        double rate=dead(s[201],.025);
        double ankle=p[58]*pitch+p[59]*rate;
        ankle=clip1(ankle,.19);
        double hip=p[92]*pitch+p[93]*rate;
        hip=clip1(hip,.18);
        u[2]+=hip*blend;
        u[11]-=hip*blend;
        u[4]+=ankle*blend;
        u[13]-=ankle*blend;
        if(p[61]>0.){
            double standby[14];
            if(p[10]>1.5)hold(p+64,s+220,o,standby);
            else quiet(p+64,s+220,o,standby);
            double w=(s[3]-p[94])/p[95];
            if(w>1.)w=1.;if(w<0.)w=0.;
            for(int i=0;i<14;i++)u[i]+=w*p[61]*(standby[i]-u[i]);
        }
    }else if(walk){
        for(int i=220;i<240;i++)s[i]=0.;
    }
    if(p[62]>0.){
        for(int i=0;i<14;i++){
            double diff=u[i]-o[34+i];
            double inc=clip1(diff,p[62]);
            u[i]=o[34+i]+inc;
        }
    }
    return allocate(u);
}
