"""Ground adaptation experiment C13. Keep the learned output map and
the three-point pitch forecast fixed. Estimate a second, bounded softness
index from actuator and attitude history. Never read the simulation surface.
"""
from . import recover_speed,refine,walk
from pathlib import Path
from .trial import ROOT,OUT
import sys

INDEX="""
static double read_signature(double*a,const double*o){
    double b[PAR_C],sum=0.;
    touch_c(a+194,o,b);
    for(int i=0;i<PAR_C;i++)sum+=signature_c[i]*b[i];
    /* Clip extreme residuals. Over 420 ms of calls. */
    sum=bound(sum,-.7,1.5);
    int j=(int)a[38];
    a[39]+=(sum-a[40+j])/21.;
    a[40+j]=sum;
    a[38]=j==20?0.:j+1;
    a[61]=.93*a[61]+.07*a[39];
    return a[39];
}
"""
def source():
    c=recover_speed.source()
    ins=c.index("static int eligible")
    c=c[:ins]+(ROOT/'v2/compliance.c').read_text('utf8')+(ROOT/'v2/cushion12/weights.h').read_text("utf8")+INDEX+c[ins:]
    for old,new in [
        ('if(!update(a,o,prediction(a,o,u)))','read_signature(a,o);\n    if(!update(a,o,prediction(a,o,u)))'),
        ('int ready=recent && o[48]>.055 && !a[35];',
        '''double evidence= k[1]<0.?(.5*a[39]+.5*a[61]):a[39];
    int ready=recent && o[48]>.055 && !a[35] && evidence>=fabs(k[1]);'''),
        ('o[3]<-k[1]','o[3]<-.033'),
        ('target*=1.-recover;','''/* Gradual speed return when yaw and pitch recover, accelerated
           when the support begins to resemble its hard reference. */
        double firm=bound((.5-a[39])*3.,0.,1.);
        target*=1.-recover*(k[3]>0.?(k[6]<0.?firm:1.):0.);'''),
        ('if(k[6]<0. && recover>=1.', 'if(k[6]<0. && firm>.85 && recover>=1.')
    ]:
        assert c.count(old)==1
        c=c.replace(old,new)
    return c

def grid():
    out={}
    for i,name in enumerate(('r122','r112','r052','r111','r081')):
        for j,s in enumerate([.8,-.78,-.84,.91]):
            k=refine.grid()[name].copy()
            k[1]=s
            out[f'e{i}{j}']=k
    return out
