from impulse.suite import *
from impulse.finalsuite import restore,metadata,HASH
DIR=ROOT/'advance'
STORE=ROOT/'runs/advance'
STORE.mkdir(exist_ok=True,parents=True)
LEVELS=[.14,.24,.34,.44,.54,.68,.84,1.,1.2]
def plan(start=92000000,n=1296):
    return [(*c[:5],w,c[6]) for c in grid(start,n,LEVELS) for w in WAVES]
def init_collect():
    global lab
    lab=Lab(True,walk=False,source=restore())
def collect(c):
    data=lab.simulate(c,'execution')
    y,z,_,_,x,_,_=data
    r=score(c,data)
    a=np.zeros((len(y),65),'f')
    a[:,:34]=y[:,16:50]
    a[1:,34:48]=y[:-1,50:64]
    a[:,48:51]=x[:,:3]
    a[:,51:]=y[:,50:64]
    return a,r
def train():
    cases=grid(91000000,864,[.24,.44,.54,.68,.84,1.])
    folder=STORE/'train'
    folder.mkdir(exist_ok=False)
    start=time.time()
    arr=np.lib.format.open_memmap(folder/'xy.npy',mode='w+',shape=(len(cases),350,65),dtype='f')
    with ProcessPoolExecutor(9,initializer=init_collect) as pool,gzip.open(folder/'index.gz','xb') as f:
        for i,(a,r) in enumerate(pool.map(collect,cases,chunksize=4)):
            arr[i]=a
            f.write((dump([cases[i],r])+'\n').encode())
            if i%400==0:print(i,len(cases),round(time.time()-start,2),flush=True)
    arr.flush()
    print('done',len(cases),time.time()-start)
if __name__=='__main__':
    assert sha(MODEL.read_bytes())==HASH
    if sys.argv[1]=='train':train()
    if sys.argv[1]=='dev':
        import impulse.suite as suite
        suite.OUT=STORE
        suite.execute('dev',grid(91010000,432,LEVELS),['base','execution','test'],['full'],9,restore())
