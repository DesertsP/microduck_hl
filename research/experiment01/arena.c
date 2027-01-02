/* Independent simulation-only motion analysis. No channel back to the actor. */
static double *track;
static const double* tips;
API void trace_to(double*data,const double*foot){track=data;tips=foot;}
static void telemetry(mjModel*m,mjData*d,Force force,int t,int k){
    double *v=track+32*t;
    int ball=m->ngeom-1;
    for(int i=0;i<3;i++){
        v[i]=d->qpos[35+i];v[3+i]=d->qvel[34+i];
        v[6+i]=d->xpos[30+i]+d->xmat[90+3*i]*.0380868926-d->xmat[92+3*i]*.083668712;
    }
    for(int i=0;i<d->ncon;i++){
        mjContact*c=d->contact+i;
        int a=c->geom[0],b=c->geom[1];
        if(c->efc_address<0||a<0||b<0)continue;
        double f[6];force(m,d,i,f);
        if(a==ball||b==ball){
            int g=(a==ball?b:a);
            if(g!=0){
                int body=m->geom_bodyid[g];
                int slot=(body==6?9:(body==15?10:11));
                if(f[0]>v[slot])v[slot]=f[0];
            }
        }else if(a==0||b==0){
            int g=a==0?b:a;
            int body=m->geom_bodyid[g];
            int slot=body==6?12:(body==15?13:14);
            if(f[0]>v[slot])v[slot]=f[0];
            if(f[0]>.2)v[15]=1.;
        }
    }
    for(int i=0;i<14;i++){
        double speed=fabs(d->qvel[6+2*i]);
        if(speed>v[16])v[16]=speed;
    }
    if(k==3){
        for(int j=0;j<2;j++){
            int g=j?73:27;
            const double*points=tips+j*193;
            double lowest=1.;
            for(int i=0;i<(int)points[0];i++){
                double h=d->geom_xpos[g*3+2];
                for(int a=0;a<3;a++)h+=points[1+3*i+a]*d->geom_xmat[g*9+6+a];
                if(h<lowest)lowest=h;
            }
            v[17+j]=lowest;
            v[19+j]=d->geom_xpos[g*3];
            v[21+j]=d->geom_xpos[g*3+1];
        }
        v[23]=d->xmat[15];v[24]=d->xmat[17];v[25]=d->xmat[16];
        v[26]=d->qvel[4];
        for(int i=0;i<3;i++)v[27+i]=d->subtree_com[3+i];
    }
}
