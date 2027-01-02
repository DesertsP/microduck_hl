"""Additional cancellation probe. Same task identity, delayed nonzero packets."""
from .blind import *
from . import audit
def stale(job,actor):
    if job[-1] not in ('stale','delayed'):return command(job,actor)
    def inject(x,*args):
        original_inputs(tuple(job[:2])+('cancel',),actor)(x,*args)
        x[251:,:3]=j.COMMANDS[job[0][1]]
        if job[-1]=='stale':x[251:,6]=250
    return inject
def begin():
    setup()
    j.inputs_for=stale
def check(item):
    job,ref,k=item
    values=[]
    for i,p in enumerate([SOFT,k]):
        setp(p)
        result=[]
        for tag in ('stale','delayed'):
            r,y,z,l,q,v=j.trial(job[:2]+[tag],'test',True)
            assert ref[i]['prefix5']==r['prefix5']
            result.append([int((l[250:,3]>.001).sum()),ref[i]['hash']==r['hash'],r['stable_end']])
        values.append(result)
    return job,values
if __name__=='__main__':
    sys.path.insert(0,str(root.parent))
    k=verify()
    jobs=[(job,g,k)for (_,job),g in audit.load('long')if job[-1]=='cancel']
    with ProcessPoolExecutor(12,initializer=begin) as pool,gzip.open(archive/'revoked.gz','xt')as f:
        for row in pool.map(check,jobs,chunksize=3):
            f.write(json.dumps(row,allow_nan=False)+'\n')

