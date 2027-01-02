/* After each mj_step. Kinematics and contact forces correspond to the
 * same evaluation on the pre-integration pose. This code is not linked
 * into the controller. */
static double *hist;
static int weak;
API void trace_to(double*v,int w){hist=v;weak=w;}
static void capture(mjModel*m,mjData*d,Config*c,Force force,int t,int k){
    double *h=hist+18*(4*t+k);
    for(int i=0;i<3;i++)h[i]=d->subtree_com[3+i];
    for(int j=0;j<2;j++){
        int g=(int)c->feet[j];
        int mesh=m->geom_dataid[g],n=m->mesh_vertnum[mesh];
        for(int a=0;a<3;a++)h[3+j*3+a]=d->geom_xpos[3*g+a];
        /* Only the end of airborne control frames contributes to clearance.
           Leave all force, CoM and footprint channels at 200 Hz. */
        if(k!=3 || t<50 || t>=210)continue;
        int active=0;
        for(int i=0;i<d->ncon;i++){
            mjContact *ct=d->contact+i;
            if(ct->efc_address<0||(ct->geom[0]!=0&&ct->geom[1]!=0))continue;
            double f[6];force(m,d,i,f);
            if(f[0]>.2)active=1;
        }
        if(active)continue;
        double low=1.;
        for(int i=0;i<n;i++){
            double z=d->geom_xpos[3*g+2];
            for(int a=0;a<3;a++)
                z+=d->geom_xmat[9*g+6+a]*m->mesh_vert[3*(m->mesh_vertadr[mesh]+i)+a];
            if(z<low)low=z;
        }
        h[9+j]=low;
    }
    for(int i=0;i<d->ncon;i++){
        mjContact *ct=d->contact+i;
        int g=ct->geom[0]==0?ct->geom[1]:(ct->geom[1]==0?ct->geom[0]:-1);
        if(g<0 || ct->efc_address<0)continue;
        double f[6];force(m,d,i,f);
        int leg=g==(int)c->feet[0]?0:(g==(int)c->feet[1]?1:2);
        h[11+leg]+=f[0];
        h[14]+=1.;
        if(f[0]>.2)h[15]=1.;
    }
    for(int i=0;i<14;i++){
        double v=fabs(d->qvel[6+2*i]);
        if(v>h[16])h[16]=v;
        h[17]+=d->ctrl[i]*d->ctrl[i];
    }
}
