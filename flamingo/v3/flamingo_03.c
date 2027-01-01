/* Low flamingo. All 14 targets are joint angles, translated to offsets below.
   Observations are gravity, gyro and encoders. No simulator inputs. */
static const double m3[96]={
    -0.3680177324567413, 0.28991873965714904, -0.7965062879552259, -0.7405892141576166,
    -0.0781337851878937, 0.5156542854515633, 0.14351159931059557, 1.5339159528478954,
    -0.30619921798015765, 0.3442845667583419, 0.2380265301332785, -0.040959750659646826,
    -0.35263139949166095, -0.4969277869004041, -0.3198674052513584, -0.08566716295573126,
    -0.3256865146742143, -0.09611410568852492, 0.3981251876931998, 0.5304243631721378,
    0.4086882241408606, 1.1297960956425304, -0.20175283109915643, 0.29511778015313306,
    0.3181317601513736, 0.40898558476538527, -0.005427883601597581, -0.30884019049757777,
    0.6920011811872383, 0.5361995937577722, 0.988139877782671, 0.5345937792981684,
    0.9072634253095174, 0.7679214788342453, 1.2586220962757153, 0.5304982365639551,
    0.7007025763037781, 0.7178436282684595, 1.0975088050856283, 0.49852339578358607,
    0.3163056181875405, 0.25181259000036055, 0.2653137302290286, 0.20694075831333233,
    0.17987130569283588, 0.1320047817611676, -0.0569661500015238, -0.01856688185240477,
    0.21824864636329355, 0.5170747670081783, -0.05457862247701119, -0.023673870599877,
    0.7718224289214592, 0.10434534462858218, -0.1806910178205095, 0.4020284423691216,
    -0.045727498094932324, -0.2762225584317255, -0.4257503241228713, 0.035236431524480444,
    1.2938355869545621, 0.021210058605231383, 0.891742600873275, 0.8529878181628189,
    0.7850892335650341, 0.006632879588053024, 0.04918171777465333, 0.009356453064005756,
    -0.03660710329746807, -0.07708243095484942, 0.016596028328405336, 0.06105463953790619,
    -0.11320416512854697, 0.000735558283363566, 0.017266231951786795, -0.034529955208502515,
    0.02959806930487737, 0.11126357533036535, 0.02420423133417375, 0.3189122986613854,
    0.12666753619404136, 0.35033611333155157, 0.006251921735563678, -0.04996736046282196,
    -0.006422772739745241, -0.03159566775327668, -0.007428298563444544, -0.0005870516250438302,
    -0.0005185034815155168, -0.05208824970903657, -0.012563380954960356, 0.10018093047896864,
    0.05885020131499115, -0.04593536237371241, 0.03604454456528457, -0.08301541675249273
};
static const double zero3[]={0,-.0873,-.4579,-.0049,.453,.3491,.3491,0,0,0,.0873,.4579,.0049,-.453};
static double rise3(double x,double a,double b){
  double t=bound((x-a)/(b-a),0.,1.);
  return t*t*(3.-2.*t);
}
static double bell3(double t,double a,double b,double c,double d){
  return rise3(t,a,b)*(1.-rise3(t,c,d));
}
API int flamingo(const double*p,double*s,const double*o,double*u){
    int ret=control(p,s,o,u);
    if(ret || s[0]!=NORMAL)return ret;
    const double *k=m3;
    double t=(s[3800]++-50.)*.02;
    if(t<0. || t>=5.9)return APPLIED;
    const double *post=p+(int)p[(int)p[5]+2];
    double gait[14],trim[14]={0};
    memcpy(gait,u,sizeof(gait));
    postural_trim(post,o,trim);
    double pitch=o[3],roll=o[4],rate=-o[0],pdot=-o[5]*o[1]+o[4]*o[2];
    double r=bound((t-3.10)*k[63],0.,2.);
    double x=t<3.10?t:1.50-r;
    double a=rise3(x,.02,k[28]),b=rise3(x,k[29],k[30]);
    double hip=rise3(x,k[31],k[32]);
    double tuck=rise3(x,k[33],k[34]);
    double boost=bell3(x,k[35],k[36],k[37],k[38]);
    double active=bell3(t,0.,.28,5.22,5.86);
    double forward=t<3.1?1.:k[62];
    for(int i=0;i<14;i++){
        double A=post[64+9*14+i]+zero3[i];
        double mix=i>=9?tuck:((i==1 || i==0)?hip:b);
        if(i==9)mix=hip;
        double F=A+(k[14+i]-A)*a;
        u[i]=F+(k[i]-F)*mix-zero3[i];
    }
    double push=boost*forward;
    u[3]+=k[39]*push;u[2]+=k[40]*push;u[4]+=k[41]*push;
    u[12]+=k[42]*push;u[11]+=k[43]*push;u[13]+=k[44]*push;
    u[1]+=k[45]*push;u[10]+=k[46]*push;u[5]+=k[47]*push;
    double tracking=rise3(x,k[48],k[49]);
    double pdes=k[50]*b+k[51]*push;
    double err=pitch-pdes;
    double dp=clip1(k[52]*err+k[53]*pdot,.22)*tracking;
    double dr=clip1(k[54]*(roll-k[55])+k[56]*rate,.14)*tracking;
    u[4]+=dp;u[2]+=dp*k[57];u[3]+=dp*k[58];u[13]-=dp*(1.-tuck);
    u[1]+=dr;u[10]+=dr*k[59];
    double fold=clip1(k[60]*(roll-k[55])+k[61]*rate,.36)*tuck;
    u[12]+=fold;u[11]+=.5*fold;u[13]+=.5*fold;
    /* Landing is a separate feedback phase: follow predicted attitude and
       align the two feet while both legs return to a neutral stance. */
    double z=t-3.10;
    double recover=bell3(z,.72,1.02,1.78,2.29);
    double neutral=bell3(z,.78,1.16,1.38,1.85);
    double assist=bell3(z,.37,.77,.88,1.14);
    double brake=clip1(k[64]*(pitch+k[65]*assist)+k[66]*pdot+k[67]*neutral,.24)*recover;
    u[4]+=brake;u[13]-=brake;
    u[2]+=brake*k[68];u[11]-=brake*k[68];
    u[3]+=brake*k[69];u[12]-=brake*k[69];
    u[1]+=k[70]*neutral+k[71]*assist;
    u[10]+=k[72]*neutral+k[73]*assist;
    u[13]+=k[74]*assist;u[4]+=k[75]*assist;
    u[5]+=k[76]*neutral;
    u[12]+=k[77]*assist;u[11]+=.5*k[77]*assist;u[13]+=.5*k[77]*assist;
    u[1]+=k[78]*bell3(x,.67,.84,.935,1.17);
    if(k[79]>0.)u[1]=fmin(u[1],k[79]-zero3[1]);
    double hold=rise3(x,.84,1.14);
    u[1]-=hold*clip1(k[80]*(o[7]+zero3[1]-k[81])+k[82]*o[21],.074);
    double droll=(roll-k[55])*k[83]+k[84]*rate;
    double strap=bell3(x,.67,.855,1.04,1.31)*clip1(droll,.10);
    u[3]+=strap;u[2]+=.52*strap;u[4]+=.48*strap;
    u[5]+=k[85]*hold;u[4]+=k[86]*hold;
    u[11]+=k[87]*hold;
    u[0]+=k[88]*bell3(x,.49,.78,.90,1.15);
    u[1]+=k[89]*bell3(z,1.34,1.68,1.82,2.15);
    u[10]+=k[90]*bell3(z,1.39,1.74,1.92,2.24);
    u[0]+=k[91]*neutral;u[9]+=k[92]*neutral;
    u[4]+=k[93]*neutral;u[13]+=k[94]*neutral;
    u[3]+=k[95]*neutral;u[2]+=.52*k[95]*neutral;u[4]+=.48*k[95]*neutral;
    for(int j=0;j<14;j++){
        u[j]+=trim[j]*(1.-tracking);
        u[j]=gait[j]+active*(u[j]-gait[j]);
        u[j]=o[34+j]+clip1(u[j]-o[34+j],.125);
    }
    inside(s,u,1.);
    for(int i=0;i<14;i++)if(!valid_number(u[i]))return lockout(s,11);
    return APPLIED;
}
