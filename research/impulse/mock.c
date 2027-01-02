/* Offline mock supervisor input. No physics fields are read. Nonsensor
 * channels 51:54 are unpacked and scrubbed before invoking the service. */
static double publisher_r;
static int start_r(const double*p,double*s,const double*obs,double*u,int test){
    double o[61];memcpy(o,obs,sizeof(o));
    for(int j=51;j<55;j++){
        if(!valid_number(o[j])||o[j]<0.||o[j]!=(int)o[j])return block_r(s,37);
        o[j]=0.;
    }
    int flags=(int)obs[51],bits=(int)obs[52],token=(int)obs[53],seq=(int)obs[54];
    if(!s[3608])publisher_r=0.;
    if(seq>=350){
        /* A READY notice starts an independent, repeating publisher.
         * Delay until after receipt; end the refreshed request after 130 frames. */
        double *b=&publisher_r;
        if(s[3600]==READY_R || b[0])b[0]++;
        if(b[0]<=18 || b[0]>148)o[48]=o[49]=o[50]=0.;
        if(b[0]>148)bits|=STOP_R;
    }
    return manage_r(p,s,o,u,flags,bits,token,seq,test);
}
API int mock_base(const double*p,double*s,const double*o,double*u){return start_r(p,s,o,u,0);}
API int mock_test(const double*p,double*s,const double*o,double*u){return start_r(p,s,o,u,1);}

