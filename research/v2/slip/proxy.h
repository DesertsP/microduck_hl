/* Diagnostic kinematics only. No access to simulated contacts or ground truth.
 * o[0:48] are body rates, gravity, encoder and rate offsets, previous raw action.
 * The two-foot difference cancels unknown base translation. */
#include <math.h>

static void slip_leg_fk(const double *o, int foot, int previous, double *p, double *v) {
    static const double link[2][6][3] = {
        {{.006,.0175,-.005},{0,.0165,.0125},{.025,0,-.0185},{.022,.0357771,-.004},
         {0,.042,-.026},{-.006832,-.01821844,-.01574058}},
        {{.006,-.0175,-.005},{0,.0165,.0125},{.025,0,-.0185},{-.022,.0357771,-.004},
         {-.042,0,-.026},{.00683211,-.01821845,-.01574068}}
    };
    static const int axes[2][5][3] = {
        {{2,1,-3},{1,-3,2},{-2,-3,1},{2,1,-3},{1,-2,-3}},
        {{2,1,-3},{-1,3,2},{-2,-3,1},{1,-2,-3},{2,1,-3}}
    };
    static const double home[5] = {0.,-.0873,-.4579,-.0049,.453};
    double w[3]={o[0],o[1],o[2]}, B[3][3]={{1,0,0},{0,1,0},{0,0,1}};
    int i,j,k;
    for(j=0;j<3;j++) p[j]=v[j]=0.;
    for(i=0;i<6;i++){
        double d[3]={0};
        for(j=0;j<3;j++){
            for(k=0;k<3;k++) d[j]+=link[foot][i][k]*B[k][j];
            p[j]+=d[j];
        }
        for(j=0;j<3;j++) v[j]+=w[(j+1)%3]*d[(j+2)%3]-w[(j+2)%3]*d[(j+1)%3];
        if(i==5) break;
        int idx=foot*9+i;
        double q=o[(previous?34:6)+idx]+(foot?-1.:1.)*home[i];
        double c=cos(q),s=sin(q);
        for(j=0;j<3;j++){
            double R[3];
            for(k=0;k<3;k++){
                int axis=axes[foot][i][k];
                R[k]=axis<0?-B[-axis-1][j]:B[axis-1][j];
            }
            B[0][j]=c*R[0]+s*R[1];
            B[1][j]=c*R[1]-s*R[0];
            B[2][j]=R[2];
            w[j]+=R[2]*o[20+idx];
        }
    }
}

/* Output: horizontal speed difference m/s, left-minus-right height m,
 * its derivative m/s, and relative horizontal position error m.
 * Diagnostic signals are not estimates of the registered slip distance. */
static void slip_proxy(const double *o, double *out) {
    double p[2][3],v[2][3],target[2][3],unused[3];
    double g2=0.,h=0.,vh=0.,vv=0.,eh=0.,ee=0.;
    int i;
    for(i=0;i<2;i++){
        slip_leg_fk(o,i,0,p[i],v[i]);
        slip_leg_fk(o,i,1,target[i],unused);
    }
    for(i=0;i<3;i++){
        double g=-o[3+i],d=p[0][i]-p[1][i],dv=v[0][i]-v[1][i];
        double e=target[0][i]-target[1][i]-d;
        g2+=g*g;
        h+=g*d; vh+=g*dv; vv+=dv*dv; eh+=g*e; ee+=e*e;
    }
    if(g2<.25) g2=1.;
    out[0]=sqrt(fmax(0.,vv-vh*vh/g2));
    out[1]=h/sqrt(g2);
    out[2]=vh/sqrt(g2);
    out[3]=sqrt(fmax(0.,ee-eh*eh/g2));
}

/* Diagnostic flags only. Call once per frame while stopping after an earlier
 * intervention. Bit 1 is the leg tracking warning, bit 2 the kinematic warning.
 * They have not been tested as feedback. No action or latch is changed. */
static int slip_warnings(const double *o, const double *proxy) {
    double w2=o[0]*o[0]+o[1]*o[1]+o[2]*o[2], e2=0.;
    if(w2<9.) return 0;
    for(int j=0;j<10;j++){
        int i=j<5?j:j+4;
        double e=o[34+i]-o[6+i];
        e2+=e*e;
    }
    return (e2>=1.3*1.3?1:0) | (proxy[0]>=.65 && proxy[3]>=.10?2:0);
}
