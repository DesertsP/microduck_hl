"""Combining development operating points. The same gains run at every impulse."""
from .transit import *
def combined(name):
    m,k=couple(hybrid('rapid24',(.13,.22,.85,.19,0.)),15)
    # Left and right turns use different yaw-rate gains to account for
    # divergent lateral progress under the same pair of steering requests.
    k[39:50]=get('corner2',39)[1][39:50]
    if name=='arcE':
        k[60]=get('transit',30)[1][60]
        return (m,k),table('cradle3',18)
    if name=='arcF':
        k[53]=.03
        k[55]=.27
        return (m,k),table('cradle1')
    raise KeyError(name)
if __name__=='__main__':joint_stage(sys.argv[1],*combined(sys.argv[1]),int(sys.argv[2]))
