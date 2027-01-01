from .motion import *
from . import bench as b
from .review import read
def collect(item):
    k,g=item
    tr=[]
    original=b.bench.run
    def capture(*a,**kw):
        v,y=original(*a,**kw)
        tr.append(y)
        return v,y
    with patch.object(b.bench,'run',capture):
        _,got=b.work(k)
    assert got['stock']['trajectory']==g['stock']['trajectory']
    j=g['stock']['rise_start']
    return tr[0][j-2:j+200]
if __name__=='__main__':
    p,rows=read('motion1')
    with ProcessPoolExecutor(6,initializer=init,initargs=((HERE/'motion1/assist.c').read_text(),{'stock':[0]*6},'unified')) as pool:
        tr=np.array(list(pool.map(collect,rows)))
    np.savez(ROOT/'runs/seat_teacher/q09.npz',y=tr)
    for i,(k,g) in enumerate(rows):
        if g['stock']['fall']:
            print(i,g['stock']['fall_tick'],np.round(tr[i,[12,17,22,27,32,37,42],19]*57.3,1))
