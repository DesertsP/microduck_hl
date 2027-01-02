"""Reproduce the extra high-force counterexample without modifying the controller.
Neighbourhood is selected after seeing this failure. No prevalence inference.
"""
from .statistics import *
from .finalsuite import restore
def main(name):
    src=restore()
    c=[8311237,'sideL','split',113,6,'press',1.2]
    idx=read(name)
    ref=next(r for d,r in idx if c==d)
    assert ref['full_base']['prefix']==ref['full_test']['prefix']
    lab=Lab(True,walk=False,source=src)
    traces={};summary={}
    for k in ['base','test','execution']:
        y,z,aux,s,x,seg,off=lab.simulate(c,k,length=500)
        assert sha(y[:350].tobytes())==ref['full_'+k]['hash']
        traces[k]=y;traces[k+'_contact']=z
        traces['inputs']=x
        summary[k]=dict(first_substep=first(((z[:,:,9]<.07)|(z[:,:,10]<2**-.5)).reshape(-1)),
                 max_tilt=float(angles(y)[0].max()),last_tilt=float(angles(y)[0][-1]),
                 head=float(z[:,:,0].max()),hash=sha(y.tobytes()))
    div=first((traces['base'][:,78:92]!=traces['test'][:,78:92]).any(1))
    assert div>=c[3]
    summary['divergence']=dict(frame=div,delay_ms=20*(div-c[3]),tilt_prior=float(angles(traces['base'])[0][div-1]))
    summary['case']=c
    path=OUT/name
    np.savez_compressed(path/'counterexample.npz',**traces)
    summary['sha256']=sha((path/'counterexample.npz').read_bytes())
    print(summary,flush=True)
    jobs=[c[:3]+[t]+c[4:6]+[j/100] for t in range(108,119) for j in range(110,131)]
    execute(name+'_neighbourhood',jobs,['base','test','execution'],['full'],5,src)
    nearby=read(name+'_neighbourhood')
    assert next(r for d,r in nearby if d==c)==ref
    summary['local']=group(nearby,['full_base','full_test','full_execution'])
    summary['other_new']=[d for d,r in nearby if d!=c and r['full_test']['fall'] and not r['full_base']['fall']]
    (path/'counterexample.json').write_text(dump(summary))
    print('other new',len(summary['other_new']))
if __name__=='__main__':main(sys.argv[1])
