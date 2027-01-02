/* Offline only. M6 equations follow lab/world.py, derivative of Rhoban BAM
 * 62bd8ce via rua/pitch.py. License: third_party/BAM-LICENSE.txt.
 * ABI of controller: params, private mutable state, obs[61], raw[14].
 * Simulator truth never crosses that boundary. */
#include <mujoco/mjdata.h>
#include <mujoco/mjmodel.h>
#include <math.h>
#include <string.h>
#define API __declspec(dllexport)
typedef void (*Stepper)(mjModel*,mjData*);
typedef void (*Force)(const mjModel*,const mjData*,int,double*);
typedef int (*Controller)(const double*,double*,const double*,double*);
typedef struct {
  double home[14], low[14], high[14], kp, voltage, drop, lag, imu_lag, vel_lag;
  double scale, head, legs, ticks, feet[2], rotation[9], bias[14], fr[14];
  double ground[6], compliance[3], p[13], stopx, stopframes;
} Config;

API int inspect(mjModel *m,mjData*d,double** ptr,int size) {
  if(sizeof(Config)!=size || m->nq!=35 || m->nv!=34 || m->nu!=14 || m->nbody!=16)return 1;
  if(m->geom_friction!=ptr[0]||m->dof_frictionloss!=ptr[1]||m->geom_solref!=ptr[2])return 2;
  if(d->qpos!=ptr[3]||d->ctrl!=ptr[4]||d->geom_xpos!=ptr[5]||d->xmat!=ptr[6]||d->xfrc_applied!=ptr[7])return 3;
  if(d->qfrc_bias!=ptr[8]||d->qfrc_actuator!=ptr[9]||d->qfrc_constraint!=ptr[10])return 4;
  return 0;
}
static double clamp(double a,double lo,double hi) {return a<lo?lo:(a>hi?hi:a);}
static void dynamics(mjModel*m,mjData*d,Config*c,double*goal){
  double ex[14],sum=0,*p=c->p;
  int i,j;
  for(i=0;i<14;i++){
    j=6+2*i;
    ex[i]=d->qfrc_constraint[j]-d->qfrc_bias[j];
    sum+=fabs(d->ctrl[i]);
  }
  for(i=0;i<d->nefc;i++){
    if(d->efc_type[i]==mjCNSTR_FRICTION_DOF){
      j=d->efc_id[i]-6;
      if(j>=0 && j<28 && j%2==0)ex[j/2]-=d->efc_force[i];
    }
  }
  double vin=c->voltage-c->drop*sum;
  if (vin<7.)vin=7.;
  for(i=0;i<14;i++){
    j=6+2*i;
    double v=d->qvel[j], ext=ex[i],mot=d->qfrc_actuator[j];
    double pwm=clamp((goal[i]-d->qpos[j+1]-d->qpos[j+2])*c->kp*.166*p[0],-.97,.97);
    double quad=fabs(mot)>fabs(ext)?p[1]*ext*ext:p[2]*mot*mot;
    double decay=exp(-pow(fabs(v)/p[3],p[4]));
    m->dof_frictionloss[j]=c->fr[i]*(p[5]+fabs(ext*p[6]-mot*p[7])+decay*(p[8]+fabs(ext*p[9]-mot*p[10])+quad));
    d->ctrl[i]=p[11]*(vin*pwm-p[11]*v)/p[12];
  }
}
static void measure(mjData*d,Config*c,double*s,const double*noise) {
  int i,j;
  for(i=0;i<3;i++){
    s[i]=s[i+3]=0;
    for(j=0;j<3;j++){
      s[i]+=c->rotation[i*3+j]*d->qvel[j+3];
      s[i+3]-=c->rotation[i*3+j]*d->xmat[15+j];
    }
  }
  for(i=0;i<14;i++){
    j=6+2*i;
    s[i+6]=d->qpos[j+1]+d->qpos[j+2]-c->home[i]+c->bias[i];
    s[i+20]=d->qvel[j]+d->qvel[j+1];
  }
  for(i=0;i<34;i++)s[i]+=noise[i];
}
static int contacts(mjModel*m,mjData*d,Config*c,Force force,double*out,double*old){
  int i,j,k;
  for(i=0;i<d->ncon;i++){
    mjContact *ct=d->contact+i;
    int g=ct->geom[0]==0?ct->geom[1]:(ct->geom[1]==0?ct->geom[0]:-1);
    if(g<0 || ct->efc_address<0)continue;
    int leg=g==(int)c->feet[0]?0:(g==(int)c->feet[1]?1:-1);
    double f[6];
    force(m,d,i,f);
    if(leg<0){if(f[0]>.2)return 4;continue;}
    out[7+leg]+=f[0];out[9+leg]+=1;
    if(fabs(ct->friction[0]-m->geom_friction[3*g])>1e-6)return 8;
    double *pr=old+leg*12,*x=d->geom_xpos+3*g,*r=d->geom_xmat+9*g;
    double diff[3],speed2=0;
    for(j=0;j<3;j++)diff[j]=ct->pos[j]-x[j];
    for(j=0;j<2;j++){
      double prev=pr[j];
      for(k=0;k<3;k++){
        double local=r[k]*diff[0]+r[k+3]*diff[1]+r[k+6]*diff[2];
        prev+=pr[3+j*3+k]*local;
      }
      double delta=ct->pos[j]-prev;
      speed2+=delta*delta;
    }
    out[11+leg]+=f[0]*sqrt(speed2);
  }
  for(i=0;i<2;i++){
    int g=(int)c->feet[i];
    if(out[7+i]>0)out[11+i]/=out[7+i];
    out[13+i]=d->geom_xpos[g*3];
    out[92+i]=m->geom_friction[3*g];
    memcpy(old+i*12,d->geom_xpos+3*g,3*sizeof(double));
    memcpy(old+i*12+3,d->geom_xmat+9*g,9*sizeof(double));
  }
  return 0;
}
API int rollout(mjModel*m,mjData*d,Stepper step,Force force,Controller act,Config*c,
                const double*par,double*state,double*input,double*data,int length,int early){
  double goal[14],queue[16][14],obs[61]={0},prior[34]={0},s[34],old[24]={0};
  int t,i,j,k,idx=0,lag=(int)c->lag,stop=-1;
  if(lag<1||lag>16)return -1;
  memcpy(goal,c->home,sizeof(goal));
  for(i=0;i<lag;i++)memcpy(queue[i],goal,sizeof(goal));
  for(t=0;t<length;t++){
    double *in=input+t*44,*o=data+t*96;
    int status=0;
    if(c->stopx>0 && d->qpos[0]>=c->stopx && stop<0)stop=t;
    measure(d,c,s,in+10);
    for(i=0;i<34;i++)obs[i]=(double)(float)((t&&((i<6&&c->imu_lag)||(i>=20&&c->vel_lag)))?prior[i]:s[i]);
    memcpy(prior,s,sizeof(s));
    memcpy(o+16,obs,34*sizeof(double));
    for(i=0;i<7;i++)obs[i+48]=stop>=0?0.:(double)(float)in[i];
    o[94]=obs[48];o[95]=stop;
    if(act(par,state,obs,o+50)){o[15]=16;return t+1;}
    for(i=0;i<14;i++){
      double raw=(double)(float)o[i+50];
      obs[34+i]=raw;o[i+50]=raw;
      if(!(fabs(raw)<1e6)){o[15]=16;return t+1;}
      double a=t?(i>=5&&i<=8?c->head:c->legs):1.;
      double u=c->home[i]+c->scale*raw;
      if(t)u=a*u+(1.-a)*o[i+64-96];
      o[i+64]=u;o[i+78]=clamp(u,c->low[i],c->high[i]);
      if(fabs(u-o[i+78])>1e-7)status|=1;
    }
    memcpy(d->xfrc_applied+6,in+7,3*sizeof(double));
    for(i=0;i<2;i++){
      int g=(int)c->feet[i];
      double x=d->geom_xpos[g*3];
      int zone=x<3?0:(x<7?1:2);
      m->geom_friction[3*g]=c->ground[zone*2+i];
      m->geom_solref[2*g]=c->compliance[zone];
    }
    double limit=100.*m->opt.timestep;
    for(k=0;k<(int)c->ticks;k++){
      for(j=0;j<14;j++)goal[j]+=clamp(queue[idx][j]-goal[j],-limit,limit);
      memcpy(queue[idx],o+78,sizeof(goal));
      idx=(idx+1)%lag;
      dynamics(m,d,c,goal);
      step(m,d);
    }
    memcpy(o,d->qpos,7*sizeof(double));
    if(!(o[2]>=.07 && (1.-2.*(o[4]*o[4]+o[5]*o[5]))>=.7071067811865476))status|=2;
    status|=contacts(m,d,c,force,o,old);
    for(i=0;i<mjNWARNING;i++)if(d->warning[i].number)status|=8;
    o[15]=status;
    if((status&~1) || (status&&early) || (stop>=0&&t+1-stop>=c->stopframes))return t+1;
  }
  return length;
}
