"""Open-loop teacher data in an offline-only branch for local feedback design."""
from .teacher import *
from terrain.bench import commands
import itertools

def store_probe(item):
    n,k,c=item
    bench=runner.bench
    row,y,aux=bench.run(*c,"adaptive",k,trace=True)
    t=int(row["first_trigger"])
    if t>=0:
        x=observation(y,commands(c[0],c[1])[0])
        path=runner.storage/('-'.join(map(str,c))+'-'+n+'.npy')
        piece=x[t:,:51].astype("f")
        np.save(path,piece)
        row['sensors_sha']=sha(piece.tobytes())
    row.update(actor=n,new_source=True)
    return row

def variants():
    return {f'q{i:02}':[th,.07,1.,lim,lim,.25,dur,0,1,0,0,0]
            for i,(th,lim,dur) in enumerate(itertools.product((.075,.09),(.18,.34),(12,500)))}

if __name__=="__main__":
    name=sys.argv[1]
    run(name,variants(),list(subset(theta=.0749)),source(),save=True,initializer=setup,runner=store_probe)
    summarize(name)
