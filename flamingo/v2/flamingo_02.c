/* Low-lift Rooster. Pure C joint-space trajectory, IMU pitch and staged transfer.
   Follows chaowang111's v5b objective: unload then lift 30 mm, dwell briefly,
   settle onto both feet. No rollout state, contact or randomisation labels. */
static double ph(double t, double a, double b){
  double x=bound((t-a)/(b-a),0.,1.);
  return x*x*(3.-2.*x);
}
static double pulse2(double t,double a,double b,double c,double d){
  return ph(t,a,b)*(1.-ph(t,c,d));
}
static const double param2[48]={
    0.3665280441533, 0.24477507183374764, 0.3186972553338122, 0.5209693101431784,
    0.5686196403428977, 0.8191403760878306, 0.8577673809334732, 0.3352493580552805,
    0.05233860211422923, -0.8938476638134368, 0.10300197233950135, 0.11968883910525754,
    0.21130528408069926, 0.4835344182102856, 0.03867682718612062, -0.17591937714361766,
    0.11968221155307529, 0.07721244155765514, -0.015157582423254306, 0.04393063010328359,
    0.19585253197986602, 0.26718429733968413, 0.10076283896198057, -0.13816360054569246,
    0.0255164481351926, 0.14755145081161097, -0.23912950877286426, 0.07414334352264192,
    -0.09546634832504411, 0.710969098626392, 0.0593817830837359, -0.019258733354085393,
    -0.09404817974172064, 0.053132725795759665, -0.1113229352515686, 0.05427388320374135,
    -0.0368424417494873, -0.017770593499522817, -0.42703419109259955, 0.1376312717320327,
    0.013726949115878262, -0.039474624005471984, -0.020962713740897317, 0.46545050955354117,
    0.027150747897454426, -0.1060168997512866, -0.015824697530059332, -0.08911762308964356
};
static const double feedback2[16]={
    0.3523778062137709, -0.11493171255309538, 0.008371137463367907, 0.11615990663325948,
    -0.004902988593120807, 0.31832974586347856, 0.05725309186848048, 0.003813429271041533,
    -0.022028817070328086, -0.15291398862075165, -1.4090714280204695, 0.04068386218027451,
    0.02794897534271647, 0.042229773725049956, -0.028395097412159658, -0.06786298986099137
};
static const double settle2[12]={
    -0.14249924673456585, 0.8500725848109235, 0.07302738236675602, 0.19307280109701266,
    -0.05742720906841833, 0.31582483767328234, 0.3436118890924858, 0.05581586509925579,
    0.06842262024757008, -0.06452773750005635, 0.00414785914847355, -0.08222922079706001
};
API int flamingo(const double*p,double*s,const double*o,double*u){
    int ret=control(p,s,o,u);
    if(ret || s[0]!=NORMAL)return ret;
    double t=(s[3800]++-50.)*.02;
    if(t<0. || t>=2.8)return APPLIED;
    const double *k=param2;
    const double *post=p+(int)p[(int)p[5]+2];
    double gait[14],trim[14]={0};
    memcpy(gait,u,sizeof(gait));
    for(int j=0;j<14;++j)u[j]=post[64+9*14+j];
    postural_trim(post,o,trim);
    double pitch=o[3],gyro=o[1],lean=o[4],rate=-o[0];
    double x=t-.6;
    double pre=pulse2(x,.0,k[0],k[0]+.01,k[0]+k[1]);
    double shape=pulse2(x,k[2],k[3],k[4],k[5]);
    double lean0=pulse2(x,.08,.47,k[4],k[5]+.14);
    double load=pulse2(x,.08,k[0],.50,.83);
    double tilt=pulse2(x,.24,.58,k[4],k[5]+.05);
    double late=pulse2(x,k[4],k[5]-.02,k[5]+.04,k[5]+.34);
    double shorten=k[6]*pre+k[8]*tilt+k[10]*late;
    double extend=k[7]*pre+k[9]*shape+k[11]*late;
    u[1]+=k[12]*pre+k[13]*tilt+k[14]*late;
    u[10]+=k[15]*pre+k[16]*tilt+k[17]*late;
    u[2]+=shorten*.53+k[18]*tilt;u[3]+=shorten;u[4]+=shorten*.47+k[19]*pre+k[20]*tilt;
    u[11]+=extend*.53+k[21]*shape;u[12]+=extend;u[13]+=extend*.47+k[22]*shape;
    u[5]+=k[23]*lean0;u[6]+=k[24]*lean0;u[7]+=k[25]*lean0;u[8]+=k[26]*lean0;
    u[0]+=k[27]*tilt;u[9]+=k[28]*tilt;
    /* Euler pitch rate with yaw projection when leaning on the support foot.
       The loaded ankle carries most of the instantaneous correction. */
    double pdot=-o[5]*gyro+o[4]*o[2];
    double align=pulse2(x,.18,.375,.8,1.15);
    double diag=pulse2(x,.28,.50,.61,.85);
    double mid=pulse2(x,.30,.53,.63,.84);
    double pfix=clip1(k[29]*pitch+k[30]*pdot+k[31]*diag,.15)*align;
    u[4]+=pfix;u[13]-=pfix*(1.-shape);
    u[2]+=k[32]*pfix;u[3]+=k[33]*pfix;
    u[11]-=k[32]*pfix;u[12]-=k[33]*pfix;
    u[0]+=k[34]*pre+k[35]*late;
    u[9]+=k[36]*pre;
    double save=clip1(k[37]*o[2],.11)*align;
    u[0]+=save;
    u[7]+=k[38]*pre+k[39]*late;
    u[10]+=k[40]*mid;u[1]+=k[41]*mid;
    double strike=pulse2(x,.52,.727,.82,1.03);
    /* With the right leg still unloaded, shift its landing patch in the
       direction of predicted pitch, with opposite hip and ankle trims. */
    double d=clip1(k[42]+k[43]*(pitch+.046*pdot-.061),.245)*strike;
    u[11]+=d;u[13]-=d;
    u[4]+=k[44]*strike;
    double rock=clip1(k[45]*(pitch+.075*pdot-.035),.145)*pulse2(x,.48,.71,1.02,1.30);
    u[4]+=rock;u[13]-=rock;
    u[0]+=strike*k[46];u[10]+=strike*k[47];
    const double *f=feedback2;
    if(f[0]>0.){
        /* Shape the support hip early. Keep room for the elastic deflection. */
        u[1]=fmin(u[1],f[0]);
        double tracking=pulse2(x,.34,.50,.85,1.06);
        double base=.089*pulse2(x,.28,.64,.67,.86)-.053*pulse2(x,.731,.96,.99,1.195);
        double error=pitch-base;
        double trend=error+.039*pdot;
        double eta=clip1(f[1]*error+f[2]*pdot,.15)*tracking;
        double toe=clip1(f[3]*trend+f[4],.165)*strike;
        u[11]+=toe;u[13]-=toe;
        double correction=clip1(f[5]*pitch+f[6]*pdot+f[7],.14)*pulse2(x,.75,.94,1.24,1.53);
        u[4]+=eta+correction;
        u[13]-=eta*(1.-shape)+correction;
        u[2]+=f[8]*correction;u[11]-=f[8]*correction;
        u[3]+=f[9]*correction;u[12]-=f[9]*correction;
        /* Trim knee tuck to the observed lateral transfer and rate. */
        double est=clip1((.478-lean)-.055*(rate-.18),.075);
        double fold=clip1(f[10]*est+f[11],.19)*pulse2(x,.41,.535,.657,.79);
        u[11]-=fold*.53;u[12]-=fold;u[13]-=fold*.47;
        u[0]+=f[12]*diag;u[9]+=f[13]*diag;
        u[1]+=f[14]*load;u[10]+=f[15]*load;
    }
    const double *r=settle2;
    double touch=pulse2(x,.565,.73,.825,1.03);
    double catch0=pulse2(x,.652,.79,.94,1.13);
    double push=pulse2(x,.31,.465,.49,.594);
    double unload=pulse2(x,.515,.615,.642,.795);
    double est=clip1((.465-lean)-.078*(rate-.4),.086);
    double rollfix=clip1((lean-.317)+.065*(rate+1.7),.135);
    double lk=(r[0]+r[1]*rollfix)*touch;
    double rk=(r[2]+r[3]*rollfix)*touch+r[4]*push+(r[5]+r[6]*est)*unload;
    u[2]+=.53*lk;u[3]+=lk;u[4]+=.47*lk;
    u[11]+=.53*rk;u[12]+=rk;u[13]+=.47*rk;
    u[1]+=r[7]*touch+r[8]*catch0;
    u[10]+=r[9]*touch+r[10]*catch0;
    u[13]+=r[11]*unload;
    for(int j=0;j<14;j++){
        if(j==1||j==10)u[j]+=trim[j]*(1.-lean0);
        else u[j]+=trim[j];
        double mix=ph(t,0.,.32)*(1.-ph(t,2.20,2.8));
        u[j]=gait[j]+mix*(u[j]-gait[j]);
        u[j]=o[34+j]+clip1(u[j]-o[34+j],.134);
    }
    inside(s,u,1.);
    for(int i=0;i<14;i++)if(!valid_number(u[i]))return lockout(s,11);
    return APPLIED;
}
