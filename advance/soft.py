"""Reduce yaw assist as lateral loading increases, retaining support feedback."""
from . import unified as uni
from .unified import *
from . import light,confirm
def softer():
    src=unified()
    src=src.replace('lateral_d*1.1+turn_d','lateral_d*1.1*(1.-turn_d)+.42*turn_d')
    src=src.replace('double effort=allow*bound','double effort=.75*allow*bound')
    return src
if __name__=='__main__':
    n=int(sys.argv[1])
    uni.unified=softer
    run('soft',n)
    verify_linear('soft')
    light.screen(['soft'],n)
    confirm.run(['soft'],n)
