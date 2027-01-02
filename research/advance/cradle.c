/* Direction-specific, bounded whole-body bracing. Start only when
   estimated outward travel is high. Continue leg feedback until then. */
static void cradle_d(const double*o,double*s,double*u){
    double *a=s+3480;
    double tilt=hypot(o[3],o[4]);
    double rate=(o[3]*o[1]-o[4]*o[0])/fmax(.08,tilt);
    if(tilt<.24 || rate<-.55){a[0]=0.;return;}
    double urgency=tilt+.038*fmax(0.,rate);
    if(!a[0]){
        if(tilt<.30 || rate<.15 || urgency<.59)return;
        double sign,mag;
        int sector=direction_r(o,.045,&sign,&mag);
        a[0]=1.;a[1]=sector;a[2]=sign;a[3]=tilt;a[4]=rate;
        if(!a[6])a[6]=1.+sector;
    }
    const double *v=cradle_g+20*(int)a[1];
    if(a[0]==1. && (urgency<v[0] || tilt<v[1]))return;
    a[0]+=1.;
    double f=bound(v[18]+4.*(urgency-v[0]),0.,1.);
    for(int j=0;j<14;j++){
        int head=j>=5&&j<=8;
        double target;
        if(head)target=v[j+4]*(j>=7?a[2]:1.);
        else target=a[2]>0.?v[j+4]:-v[4+(j<5?j+9:j-9)];
        double raw=u[j]+f*v[head?2:3]*(target-u[j]);
        u[j]=o[34+j]+clip1(raw-o[34+j],v[19]);
    }
    s[3301]++;
}
