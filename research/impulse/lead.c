/* Derive short-horizon capture cues relative to the loaded and leading foot.
 * x[0:80] already includes a filtered history. No actual pressure is used. */
static void dynamics_r(const double *o,const double*x,double*d){
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double sy=o[4]-.055*o[0]>=0.?1.:-1.;
    double side=x[9]*sy;
    double dx=(l.reach-r.reach)*.5;
    double cx=.5*(l.reach+r.reach)-6.;
    double ly=48.+90.*o[7]-110.*o[4];
    double ry=-48.+90.*o[16]-110.*o[4];
    double cy=(ly+ry)*.5;
    double dy=(ly-ry)*.5;
    double vx=2.3*(o[22]-o[31]+side*(o[22]+o[31]))-1.4*(o[23]-o[32]+side*(o[23]+o[32]));
    double vy=-2.3*(o[21]+o[30]+side*(o[21]-o[30]));
    double ax=cx+side*dx,ay=cy+side*dy;
    double px=cx-10.*o[1]-vx,py=cy+10.*o[0]-vy;
    double f=x[1],s=x[2]*sy;
    d[0]=f*ax+s*ay;d[1]=f*cx+s*cy;
    d[2]=f*px+s*py;d[3]=d[2]+fabs(f*dx+s*dy);
    d[4]=d[2]+side*(f*dx+s*dy);
    d[5]=f*vx+s*vy;d[6]=vx;d[7]=sy*vy;
    d[8]=px;d[9]=sy*py;
    d[10]=f*dx*side+s*dy*side;
    d[11]=dx*side;d[12]=ay*sy;d[13]=ax;
    d[14]=sqrt(o[3]*o[3]+o[4]*o[4]);
    d[15]=sqrt(o[0]*o[0]+o[1]*o[1]);
    d[16]=o[3]*o[1]-o[4]*o[0];
    d[17]=o[3];d[18]=o[4]*sy;
    d[19]=o[1];d[20]=o[0]*sy;
    d[21]=fabs(l.reach-r.reach);
    d[22]=l.toe*(1.+side)+r.toe*(1.-side);
    d[23]=(l.edge*(1.+side)-r.edge*(1.-side))*sy;
    d[24]=f*x[24]+s*(o[21]+o[30])*.3;
    d[25]=d[0]-d[4];d[26]=f*o[48]+s*o[49];d[27]=sy;
    d[28]=fabs(l.toe)+fabs(r.toe);
    d[29]=f*d[22]+s*sy*d[23];
    d[30]=o[48];d[31]=o[49];
}
static void project_r(const double*o,const double*x,double*h,double*y){
    double d[32];
    dynamics_r(o,x,d);
    for(int j=0;j<80;j++)y[j]=x[j];
    for(int j=0;j<32;j++){
        y[80+j]=d[j];
        y[112+j]=h[j];
        y[144+j]=d[j]-h[j];
        h[j]+=.33*(d[j]-h[j]);
    }
}
