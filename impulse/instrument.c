/* Offline instrumentation after mj_step. Normal forces are summed per
   body group within a physics tick before taking any temporal peak. */
static double *telemetry;
API void observe(double *dest){telemetry=dest;}
static void observe_step(mjModel*m,mjData*d,Config*c,Force force,int tick){
    double*line=telemetry+tick*16;
    for(int i=0;i<d->ncon;i++){
        mjContact*ct=d->contact+i;
        int g=ct->geom[0]==0?ct->geom[1]:(ct->geom[1]==0?ct->geom[0]:-1);
        if(g<0 || ct->efc_address<0)continue;
        double f[6];force(m,d,i,f);
        int b=m->geom_bodyid[g];
        int group=(b==10)?0:(b>=7&&b<=9)?1:b==1?2:
                  (g==(int)c->feet[0])?4:(g==(int)c->feet[1])?5:3;
        line[group]+=f[0];
    }
    for(int i=0;i<14;i++){
        int q=6+i*2;
        line[6]=fmax(line[6],fabs(d->qfrc_actuator[q]));
        line[7]=fmax(line[7],fabs(d->qfrc_constraint[q]));
        line[8]=fmax(line[8],fabs(d->qvel[q]));
    }
    line[9]=d->qpos[2];
    line[10]=1.-2.*(d->qpos[4]*d->qpos[4]+d->qpos[5]*d->qpos[5]);
    line[11]=d->xpos[10*3+2];
    for(int i=0;i<2;i++)for(int a=0;a<2;a++)
        line[12+2*i+a]=d->geom_xpos[(int)c->feet[i]*3+a];
}
