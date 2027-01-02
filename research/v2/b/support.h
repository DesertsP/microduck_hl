/* Sagittal fore/aft placement and clearance relative to the opposite sole.
 * Dimensions in mm, fitted to the *nominal kinematics*, no ground truth.
 * Reflect the right leg to a left-handed copy before comparing the two.
 * Inputs are joint deflections relative to runtime home. */
typedef struct FootB {
    double reach, down, toe, edge;
} FootB;
static FootB foot_b(const double *o, int i) {
    int j=i?9:0;
    double side=i?-1.:1.;
    double yaw=-side*o[6+j], roll=side*o[7+j]-.0873;
    double h=side*o[8+j], shin=h-side*o[9+j], sole=shin+side*o[10+j];
    double sn=sin(yaw),cs=cos(yaw), sp=sin(roll),cp=cos(roll);
    double x=-2.-22.366*cos(h)-35.54944*sin(h)+18.38193*cos(shin)-37.7638*sin(shin)
               +6.832*cos(sole)-18.21844*sin(sole);
    double z=22.366*sin(h)-35.54944*cos(h)-18.38193*sin(shin)-37.7638*cos(shin)
               -6.832*sin(sole)-18.21844*cos(sole);
    double y=31.25942*cp-sp*z;
    z=31.25942*sp+cp*z-17.5;
    double ax=o[3]*cs+side*o[4]*sn, ay=-o[3]*sn+side*o[4]*cs, az=o[5];
    double toe=ax*cos(sole)-(az*cp-ay*sp)*sin(sole);
    double edge=ay*cp+az*sp-.035*az;
    FootB r;
    r.reach=6.+cs*x-sn*y+o[3]*z;
    r.down=6.*o[3]+17.5*side*o[4]+ax*x+ay*y+az*z+27.*fabs(toe)+21.*fabs(edge);
    r.toe=toe;
    r.edge=edge;
    return r;
}
/* Interpolating coordinates. Modulate the affine gain schedule with geometry,
 * fore/aft tracking residuals, speed, support-side motion and command activity. */
static void phase_b(const double *o, double *z) {
    FootB l=foot_b(o,0), r=foot_b(o,1);
    z[0]=1.;
    z[1]=clip1((l.down-r.down)*.125,1.);
    z[2]=clip1((l.reach-r.reach)*.023,1.5);
    z[3]=clip1((l.reach+r.reach-12.)*.036,1.5);
    z[4]=clip1((l.toe+r.toe)*3.,1.5);
    z[5]=clip1((l.toe-r.toe)*3.,1.5);
    z[6]=clip1((o[9]+o[18])*2.7,1.);
    z[7]=clip1((o[37]+o[46])*2.7,1.);
    z[8]=clip1((o[37]+o[46]-o[9]-o[18])*2.4,1.5);
    z[9]=clip1((o[38]+o[47]-o[10]-o[19])*3.,1.5);
    z[10]=clip1(o[3]*10.,1.4);
    z[11]=clip1(o[4]*10.,1.4);
    z[12]=clip1(o[0]*.8,1.5);
    z[13]=clip1(o[1]*.8,1.5);
    z[14]=clip1((o[23]+o[32])*.15,1.5);
    z[15]=clip1((o[22]+o[31])*.2,1.5);
    z[16]=clip1(o[48]*5.,1.);
    z[17]=clip1(o[50]*.7,1.);
    z[18]=fabs(z[1]);
    z[19]=fabs(z[6]);
    z[20]=fabs(z[2]);
    z[21]=fabs(z[10]);
    z[22]=clip1((o[36]+o[45])*3.,1.2);
    z[23]=clip1((o[38]+o[47])*4.,1.2);
}
API void phase_batch_b(const double*o, int n, double*z) {
    for(int i=0;i<n;i++) phase_b(o+51*i,z+24*i);
}
