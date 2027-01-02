"""Find postures that reduce both early head impulse and trunk impact."""
from .campaign import *
from .cradle import optimize
def distribute(rows,base):
    f=np.asarray([r['peaks'] for r in rows])
    j=np.asarray([r['short'] for r in rows])
    h=np.asarray([0<=r['first_head']==r['impact'] for r in rows])
    # Prefer lower impulse without transferring a large load into the torso.
    head=1.6*(f[:,0]/75.)**2+1.8*(j[:,0]/1.25)**2+.85*h
    torso=(f[:,2]/47.)**2+(j[:,2]/.84)**2
    excess=1.7*np.maximum(0.,(f[:,2]-22.)/40.)+np.maximum(0.,(j[:,2]-.37)/.6)
    rest=.68*((f[:,1]/36.)**2+(j[:,1]/.54)**2)+.27*((f[:,3]/65.)**2+(j[:,3]/1.)**2)
    cost=head+torso+excess+rest
    missed=np.mean([r['fall'] and not a['fall'] for r,a in zip(rows,base)])
    return float(cost.mean()+.17*np.percentile(cost,90)+.1*np.percentile(head,95)+
            18.*missed+14.*np.mean([r['fall'] for r in rows]))
def run():
    optimize('cradle3',trial_cfg('rapid63'),5,46,12,48,91520000,rapid_src(),table('cradle1'),distribute)
if __name__=='__main__':run()
