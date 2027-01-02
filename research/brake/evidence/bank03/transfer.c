/* Pure C. act = sit slot, move = walk. No transfer of NN state or old targets.
 * Host invokes this explicit one-shot function at a successful slot boundary,
 * after resetting the 4096-double walk buffer. Zero startup remains unarmed.
 * State range 1860..1879 is private to this layer in each buffer.
 */
API int brake_transfer(const double *seat,double *walk){
    if (!seat || !walk || seat==walk || seat[1860]!=300. || walk[1860]!=0.)return 0;
    if (seat[0]==LOCKOUT || !seat[902])return 0;
    walk[1860]=1.;
    walk[1861]=seat[1861];
    walk[1862]=seat[1862];
    return 1;
}
static double stop_risk(const double*o,double horizon){
    return o[3]+horizon*clip1(o[1],3.);
}
API int duck_action(const double*p,double*s,const double*o,double*u,int flags,int slot){
    int t=s[900]?(int)s[901]:-50;
    int rc=brake_parent_action(p,s,o,u,flags,slot);
    if(rc || slot!=SITSTAND || t<100 || t>=300)return rc;
    s[1860]=t+1.;
    double risk=stop_risk(o,br[1]);
    s[1861]=fmax(risk,s[1861]*.94);
    s[1862]=.25*o[1]+.75*s[1862];
    if(t-100<br[0] || br[0]<=0. || risk<br[2])return rc;
    double w=bound((risk-br[2])/br[3],0.,1.);
    for(int j=0;j<3;j++){
        u[j+2]+=w*br[4+j];u[j+11]-=w*br[4+j];
    }
    u[5]+=w*br[7];
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return rc;
}
API int candidate(const double*p,double*s,const double*o,double*u){
    int rc=brake_parent_walk(p,s,o,u);
    if(rc || s[0]!=NORMAL || s[1860]<=0. || br[8]<=0.)return rc;
    double age=s[1860]-1.;
    if(age>=br[8] || fabs(o[48])>.00001 || fabs(o[49])>.00001 || fabs(o[50])>.00001){
        s[1860]=0.;return rc;
    }
    s[1860]++;
    double risk=stop_risk(o,br[9]);
    s[1861]=fmax(risk,s[1861]*br[18]);
    if(s[1861]<br[10])return rc;
    double w=bound((s[1861]-br[10])/br[11],0.,1.)*bound((br[8]-age)/5.,0.,1.);
    double v[14];
    if(br[12]!=0.)emergency(o,v);
    else memcpy(v,u,sizeof(v));
    for(int j=0;j<3;j++){v[j+2]+=br[13+j];v[j+11]-=br[13+j];}
    v[5]+=br[16];
    for(int i=0;i<14;i++){
        double z=u[i]+w*(br[12]!=0.?br[12]:1.)*(v[i]-u[i]);
        u[i]=o[34+i]+clip1(z-o[34+i],p[164]);
    }
    if(allocate(u))return lockout(s,35);
    inside(s,u,1.);
    return rc;
}
