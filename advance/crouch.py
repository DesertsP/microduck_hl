from .relaunch import *
from . import mission as flow
def assisted(src,frames=50):
    marker='static int manage_r('
    code=(DIR/'crouch.c').read_text(encoding='utf-8-sig')
    assert src.count(marker)==1
    src=src.replace(marker,code.replace('UNCOIL_FRAMES',str(float(frames)))+'\n'+marker)
    return src.replace('    int ret=duck_step(p,s,o,u,flags);\n    if(!ret&&test)ret=landing_r',
        '''    int ret=test?uncoil_d(s,o,u,flags):-1;
    if(ret<0)ret=duck_step(p,s,o,u,flags);
    if(!ret&&test)ret=landing_r''')
def launch():
    return [5.94878,246.6208,.35656,.72243,.62878,.53263,2.75011,.22659,.18868,.31838]
def trial_r(job):
    c,k=job
    return entry(c,k,'ok','test',flow.world)[0]
def probe():
    rows=load(STORE/'mission1/recover')+load(STORE/'mission2/recover')
    jobs=[(c,k) for c,k,f,r in rows if r['test']['fall'] and r['test']['begin']<0]
    folder=STORE/'uncoil';folder.mkdir(exist_ok=False)
    for frames in (18,32,50,70,90):
        src=assisted(update(recorded('mt40'),launch()),frames)
        assert 'ret=test?uncoil_d' in src
        checks(src)
        with ProcessPoolExecutor(3,initializer=setup,initargs=(src,)) as pool:
            a=list(pool.map(trial_r,jobs,chunksize=3))
        (folder/f'{frames}.json').write_text(dump(list(zip(jobs,a))))
        print(frames,len(a),sum(r['up']>=0 for r in a),sum(r['relapse']>=0 for r in a),Counter(r['reason'] for r in a),flush=True)
if __name__=='__main__':probe()
