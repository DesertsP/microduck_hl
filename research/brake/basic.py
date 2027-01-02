from .screen import *
def subset(tag,r=1):
    src=read(tag,OUT)
    falls=[k for k,g in src if g['student']['fall']]
    ok=[k for k,g in src if not g['student']['fall']]
    np.random.default_rng(2031).shuffle(ok)
    return falls+ok[:len(falls)*r]
def grid():
    a=[48,.075,.06,.10,0,0,0,0]
    b=[32,.07,.05,.08,0,0,0,0,0,0,.93,0]
    opts={}
    for j,x in enumerate([[-.08,-.06,-.07,0],[.07,-.07,-.04,0],[0,0,-.11,0],[.06,.08,.08,0],[0,0,.11,0],[-.06,.06,.035,0]]):
        opts[f'a{j}']=a[:4]+x+[0.]*12
    for j,v in enumerate([.4,.8,1.]):
        opts[f'b{j}']=[0.]*8+b[:4]+[v]+b[5:]
    return opts
if __name__=='__main__':
    tag,n=sys.argv[1:]
    run(tag,subset('bank01'),grid(),int(n),ref='bank01')
