/* Simulation-only explicit driver. Never included in the standalone package.
   The successful branch calls the exact same public functions as the user. */
API int simulate_guard(const double*p,double*s,const double*o,double*u){
    int t=(int)s[1000]++;
    if(t>=500)return 1;
    int status=duck_step(p,s,o,u,(int)p[(int)p[3]+t]);
    if(status)for(int i=0;i<14;i++)u[i]=o[34+i];
    s[2048+t]=s[0];s[2560+t]=status;
    return 0;
}
API int simulate_action(const double*p,double*s,const double*o,double*u){
    int status=duck_action(p,s,o,u,ACTION_READY,(int)p[3]);
    if(status){
        if(!s[950])s[950]=s[951]+1.;
        for(int i=0;i<14;i++)u[i]=o[34+i];
    }
    s[951]+=1.;
    return 0;
}
