"""A04. Polynomial vector law on standardized onboard observations."""
from .runner import *
from . import policy
from .trials import subset
import itertools

def vector(name,arr):
    a=np.ravel(arr)
    parts=[f'static const double {name}[{len(a)}]={{']
    for i in range(0,len(a),14):
        parts.append(",".join("%.11g"%v for v in a[i:i+14])+",")
    parts.append("};\n")
    return "\n".join(parts)

def source(path=OUT/"a03"/"quad1.npz"):
    terms=np.load(path)
    prep=vector("meanA",terms["mu"])+vector("invA",1/terms["sd"])+vector("matA",terms["w"])
    c=(policy.DIR/"impulse.c").read_text()
    c=c[:c.index("    double v[65];")]+"""
    double q[51],answer[14];
    const double*w=matA;
    for(int j=0;j<14;j++)answer[j]=*w++;
    for(int i=0;i<51;i++){
        double v=(o[i]-meanA[i])*invA[i];
        q[i]=clip1(v,5.);
        for(int j=0;j<14;j++)answer[j]+=q[i]*(*w++);
    }
    for(int i=0;i<51;i++)for(int h=i;h<51;h++){
        double v=q[i]*q[h];
        for(int j=0;j<14;j++)answer[j]+=v*(*w++);
    }
    for(int i=0;i<14;i++){
        double proposal=answer[i];
"""+c[c.index("        double change="):]
    return (PKG/'controller.c').read_text(encoding="utf8")+"\n"+prep+"\n"+c

def variants():
    return {f'p{i:02}':[th,.07,1.,lim,lim,.25,dur,0,1,0,0,0]
            for i,(th,lim,dur) in enumerate(itertools.product((.09,.10),(.14,.18,.25),(12,500)))}

if __name__=="__main__":
    name=sys.argv[1]
    run(name,variants(),list(subset(theta=.0899)),source())
    summarize(name)
