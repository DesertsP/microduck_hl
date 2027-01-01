/* Weighted interpolation over nearby development gait regimes. The only
 * inputs are the current 51 observation fields. */
static void emergency(const double *o,double *v){
    const float *m=region_data+51;
    double x[51],dist[8],sum=0.;
    int ids[8];
    for(int i=0;i<51;i++)x[i]=clip1(o[i]*region_data[i],2.);
    for(int j=0;j<8;j++){dist[j]=1e30;ids[j]=0;}
    for(int j=0;j<REGIONS;j++){
        double d=0.;
        for(int i=0;i<51;i++){
            double dx=x[i]-m[i];d+=dx*dx;
        }
        m+=51;
        if(d>=dist[7])continue;
        int h=7;
        while(h&&d<dist[h-1]){dist[h]=dist[h-1];ids[h]=ids[h-1];h--;}
        dist[h]=d;ids[h]=j;
    }
    for(int j=0;j<14;j++)v[j]=0.;
    for(int h=0;h<8;h++){
        double w=exp((dist[0]-dist[h])*.74);
        const float *g=m+ids[h]*728;
        sum+=w;
        for(int i=0;i<52;i++){
            double val=i?w*o[i-1]:w;
            for(int j=0;j<14;j++)v[j]+=val*(*g++);
        }
    }
    for(int j=0;j<14;j++)v[j]/=sum;
}
