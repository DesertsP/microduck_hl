"""Cold walk regression. No prior sit, two modes, compare every scored field."""
from .holdout import *
def init():
    global old,new,student
    info,body=resolve(DIR/'freeze')
    old=S.Lab(True,True,True,lab_source())
    new=ct.CDLL(str(S.native.compile_text('brcold',H.code(info['params'],body))))
    student=ct.CDLL(str(S.native.compile_text('brprev',PARENT())))
def worker(case):
    out={}
    for mode in ('walk','full'):
        for name in ('base','execution','student','locked'):
            if name in ('student','locked'):
                old.policies['test']=(student if name=='student' else new).candidate
                actor='test'
            else:actor=name
            out[mode+'_'+name]=S.score(case,old.simulate(case,actor,mode))
        assert out[mode+'_student']==out[mode+'_locked'],(case,mode)
    return case,out
def launch(workers,count):
    cases=S.grid(15000000,count,[.24,.44])
    folder=OUT/'cold01'
    folder.mkdir(exist_ok=False)
    locked,_=resolve(DIR/'freeze')
    info=dict(keys=cases,parent=sha(PARENT()),model=fingerprint(S.MODEL),source=locked['source'],
              driver=fingerprint(__file__),git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())
    (folder/'plan.json').write_text(json.dumps(info))
    with ProcessPoolExecutor(workers,initializer=init) as pool,gzip.open(folder/'stats.gz','xt') as f:
        for i,row in enumerate(pool.map(worker,cases,chunksize=2),1):
            f.write(S.dump(row)+'\n')
            if not i%100:print('walk',i,flush=True)
    assert i==len(cases)
    (folder/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(folder/'stats.gz'))))
if __name__=='__main__':launch(int(sys.argv[1]),int(sys.argv[2]))
