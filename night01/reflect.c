/* Reflection in the sagittal plane. Gyroscope is an axial vector.
   The two physical legs have sign-opposed angular conventions. */
static void mirror14(const double*a,double*b){
    for(int i=0;i<5;i++){b[i]=-a[9+i];b[9+i]=-a[i];}
    b[5]=a[5];b[6]=a[6];b[7]=-a[7];b[8]=-a[8];
}
API int control(const double*p,double*s,const double*o,double*u){
    int flip=p[14]>0. && o[49]>.02;
    if(s[7]!=(double)flip){
        s[0]=-s[0];s[1]=-s[1];s[7]=(double)flip;
    }
    if(!flip)return plain(p,s,o,u);
    double b[61],a[14];
    for(int i=0;i<61;i++)b[i]=o[i];
    b[0]=-o[0];b[2]=-o[2];b[4]=-o[4];b[49]=-o[49];b[50]=-o[50];
    for(int j=6;j<=34;j+=14)mirror14(o+j,b+j);
    int r=plain(p,s,b,a);
    if(r)return r;
    mirror14(a,u);
    return allocate(u);
}
