from .survival import *
def dynamic(q=5.,extra=None):
    calc="""
    s[3510]=-100.;
    if(tilt>.195){
        double y[192];
        for(int j=0;j<176;j++)y[j]=features[j];
        for(int j=0;j<12;j++)y[176+j]=a[j];
        y[188]=(float)(o[3]+.038*o[1]);y[189]=(float)(o[4]-.038*o[0]);
        y[190]=(float)sqrt(y[188]*y[188]+y[189]*y[189]);
        y[191]=a[12];
        s[3510]=collapse_r(y);
    }
"""
    code=safety_src(extra)
    return code.replace('static int step_r(',render_tree('survival','collapse_r')+'static int step_r(').replace(
     'double m=observed?',calc+'    double m=observed?').replace('if(tilt<g[1]',f'if(s[3510]<{q} || tilt<g[1]')
def refine():
    init=learned('care1')
    init[:,:2]=[.355,.25]
    train('care2',epochs=32,N=24,count=32,workers=9,body=.56,leg=.28,seed=377,source=dynamic(),
          initialize=init,condition=5.,penalty=300)
    seq=history('care2')
    tables=[learned('care1')]+[np.array(seq[i]['mu']) for i in [7,15,23,31]]
    compare('second',tables,source=dynamic())
if __name__=='__main__':refine()

