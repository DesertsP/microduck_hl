static const double early[3]={.20,-.115,-.087};
static const double late[3]={.31253,-.23164,-.10717};
#define rr_joint (s[1008]==18.?early:late)
#define rr_width (s[1008]==18.?11:12)
static int predict_tip(double*s,int j,const double*o){
    if(j>26 || (j>18 && j<23))return 0;
    const double*w=j<=18?score18:score26;
    double *mem=s+1600;
    if(j==11 || j==23)memset(mem,0,40*sizeof(double));
    for(int i=0;i<34;i++)mem[i]+=o[i];
    for(int i=0;i<6;i++)mem[34+i]+=o[i]*o[i];
    if(j!=18 && j!=26)return 0;
    double n=j==18?8.:4.,risk=w[0];
    for(int i=0;i<34;i++)risk+=w[i+1]*mem[i]/n;
    for(int i=0;i<6;i++){
        double v=mem[34+i]/n-mem[i]*mem[i]/(n*n);
        risk+=w[35+i]*sqrt(v>0.?v:0.);
    }
    if(!(risk>1.08))return 0;
    s[1008]=j;
    return 1;
}
