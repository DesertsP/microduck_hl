/* Guard only before the service detects a fall. Stop the overlay when
   inclination is declining. Re-evaluate the recovery margin each frame. */
static void brace_d(const double*o,double*s,double*u,const double*k){
    double *g=s+3480;
    double tilt=hypot(o[3],o[4]);
    double rate=(o[3]*o[1]-o[4]*o[0])/fmax(.08,tilt);
    double sign,mag;
    int direction=direction_r(o,.038,&sign,&mag);
    double threshold=k[62];
    double urgency=tilt+.036*fmax(rate,0.);
    if(tilt<.215 || rate<-.45){g[0]=0.;return;}
    if(!g[0]){
        if(tilt<.29 || urgency<threshold || rate<.1)return;
        g[0]=1.;g[1]=direction;g[2]=sign;g[3]=tilt;g[4]=rate;
    }
    int option=(int)k[61];
    const double*q=protect_params(gains_r,(int)g[1]+(option>=4?5:0));
    double force=bound(.38+(urgency-threshold)*5.,.22,1.);
    double torso=(option==1||option==4)?0.:q[3]*k[63];
    for(int j=0;j<14;j++){
        int head=j>=5 && j<=8;
        double target;
        if(head)target=q[4+j]*(j>=7?g[2]:1.);
        else target=g[2]>0.?q[4+j]:-q[4+(j<5?j+9:j-9)];
        double mix=force*(head?q[2]:torso);
        if(head && (option==3||option==6))target=0.;
        if(mix>0.){
            double z=u[j]+mix*(target-u[j]);
            u[j]=o[34+j]+clip1(z-o[34+j],.39);
        }
    }
    s[3301]++;g[0]++;
}
