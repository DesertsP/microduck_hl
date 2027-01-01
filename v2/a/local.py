"""V2 A operating point gain scheduling. All coefficients fit offline."""
from .runner import *
from . import policy
from .quad import vector
from .trials import subset
import itertools

def gains(terms):
    mu,sd,p,c,g=[terms[k] for k in ("mu","sd","p","c","w")]
    return '\n'.join((f'#define ACT_COUNT {len(c)}\n#define ACT_DIM {p.shape[1]}',
        vector("meanA",mu),vector("invA",1/sd),vector("axesA",p.T),vector("centresA",c),
        vector("lookupA",g)))

def source(path=OUT/"a03"/"local1.npz",trigger=None):
    terms=np.load(path)
    c=(policy.DIR/"impulse.c").read_text()
    if trigger:
        c=c[:c.index("    double omega=")]+trigger+c[c.index('    double v[65];'):]
    c=c[:c.index("    double v[65];")]+"""
    double q[51],zq[ACT_DIM],answer[14]={0};
    for(int i=0;i<51;i++){
        double v=(o[i]-meanA[i])*invA[i];
        q[i]=clip1(v,6.);
    }
    for(int i=0;i<ACT_DIM;i++){
        zq[i]=0.;
        for(int j=0;j<51;j++)zq[i]+=q[j]*axesA[i*51+j];
    }
    int neighbors[8]={0};
    double best[8]={1e40,1e40,1e40,1e40,1e40,1e40,1e40,1e40};
    int nh=8;
    for(int i=0;i<ACT_COUNT;i++){
        double d=0.;
        for(int j=0;j<ACT_DIM;j++){
            double v=zq[j]-centresA[i*ACT_DIM+j];
            d+=v*v;
        }
        if(d>=best[nh-1])continue;
        int at=nh-1;
        while(at>0 && best[at-1]>d){
            best[at]=best[at-1];
            neighbors[at]=neighbors[at-1];
            --at;
        }
        best[at]=d;neighbors[at]=i;
    }
    double den=0.;
    for(int i=0;i<nh;i++){
        const double*w=lookupA+neighbors[i]*52*14;
        double weight=exp(-k[9]*(best[i]-best[0]));
        den+=weight;
        for(int j=0;j<14;j++)answer[j]+=weight*(*w++);
        for(int h=0;h<51;h++){
            double v=q[h]*weight;
            for(int j=0;j<14;j++)answer[j]+=v*(*w++);
        }
    }
    for(int i=0;i<14;i++){
        double proposal=answer[i]/den;
"""+c[c.index("        double change="):]
    return (PKG/'controller.c').read_text(encoding="utf8")+"\n"+gains(terms)+"\n"+c

def variants():
    return {f'l{i:02}':[th,.07,1.,lim,lim,.25,dur,0,1,temp,0,0]
            for i,(th,lim,dur,temp) in enumerate(itertools.product((.09,.10),(.14,.18),(12,500),(.35,.90)))}

if __name__=="__main__":
    name=sys.argv[1]
    run(name,variants(),list(subset(theta=.0899)),source(OUT/"a03"/sys.argv[2]))
    summarize(name)

