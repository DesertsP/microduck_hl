"""Pre-fixed stress and routine designs for development and unused individuals."""
from .panel import *
def disturbances(start,n):
    # Paired fore/aft and diagonal tests per virtual chassis. Offset phases,
    # surfaces and lags sampled independently. No force in the teacher input.
    for i in range(n):
        seed=start+i
        rng=np.random.default_rng([seed,94423])
        for j,(lo,hi) in enumerate([(20,34),(35,60),(61,100),(101,150),(151,183),(184,199)]):
            t=int(rng.integers(lo,hi+1))
            kind=['wood','mat','patch'][int(rng.integers(3))]
            a=[0,0,'q12','near','grid'][int(rng.integers(5))]
            wait=[16,39,96][int(rng.integers(3))]
            for sign in [-1,1]:
                yield (seed,wait,False,'base',kind,a,i%5==0,t,sign*[.11,.16,.21,.26,.29,.32][(i+j)%6])
def merge_moments():
    winners=json.load(open(TMP/'moment01/final.json'))
    a=winners[0][-1][:20];b=winners[1][-1][20:40]
    return [0.]*40,a+[0.]*20,[0.]*20+b,a+b
def dev(tag,n):
    ms=merge_moments()
    k=P.knobs()['2_32'][0][40:]
    variants={'step':(ms[0]+k,None)}
    for label,m in zip(['front','rear','both'],ms[1:]):
        variants[label]=(m+[5.,5.,0.,180.,.1,1.,0.,0.,10.,0.,0.,0.,0.,0.,.39],None)
        variants[label+'_step']=(m+k,None)
    for profile,start,count in [('original',12140000,128),('fir',12142000,80)]:
        launch_panel(tag+profile,design(start,count),P.combined(),variants,n,profile)
    launch_panel(tag+'push',disturbances(12143000,96),P.combined(),variants,n)
if __name__=='__main__':dev(sys.argv[1],int(sys.argv[2]))
