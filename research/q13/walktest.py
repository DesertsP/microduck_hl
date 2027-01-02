"""Check temporal identity on paired physical simulations in both contact models."""
from . import delivery as E
from .arena import *
def init(release):
    global old,new
    code=E.payload() if release else source()
    old=S.Lab(True,True,True,lab_source())
    new=ct.CDLL(str(S.native.compile_text('balance3h',code)))
def worker(case):
    out={}
    for mode in ('walk','full'):
        for name in ('base','execution','joint','student'):
            if name in ('joint','student'):
                old.policies['test']=(old.dll if name=='joint' else new).candidate
                actor='test'
            else:actor=name
            out[mode+'_'+name]=S.score(case,old.simulate(case,actor,mode))
        assert out[mode+'_student']==out[mode+'_joint'],(case,mode)
    return case,out
def launch(workers):
    cases=S.grid(13000000,432,[.24,.44])
    folder=TMP/'walk01'
    folder.mkdir(exist_ok=False)
    info=dict(keys=cases,parent=sha(source()),model=fingerprint(S.MODEL),source=sha(E.payload()),
              driver=fingerprint(__file__),git=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())
    (folder/'plan.json').write_text(json.dumps(info))
    with ProcessPoolExecutor(workers,initializer=init,initargs=(True,)) as pool,gzip.open(folder/'stats.gz','xt') as f:
        for i,row in enumerate(pool.map(worker,cases,chunksize=2),1):
            f.write(S.dump(row)+'\n')
            if not i%250:print('walk',i,flush=True)
    assert i==len(cases)
    (folder/'end.json').write_text(json.dumps(dict(n=i,sha=fingerprint(folder/'stats.gz'))))
if __name__=='__main__':
    if sys.argv[1]=='smoke':
        init(False)
        for k in S.grid(12158100,1,[.24]):worker(k)
        print('both contact models OK')
    else:launch(int(sys.argv[1]))
