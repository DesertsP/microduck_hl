"""A80. Only start a direct rescue while the knees remain out of phase.
The signed coordinate conventions yield |q_L+q_R| as the mirrored difference.
"""
from .defer import *

def opening(beta,blob):
    raw=late(beta,blob)
    a="accepted=clock>=12. && "
    assert raw.count(a)==1
    return raw.replace(a,a+"body[7]>=body[47] && ")

if __name__=="__main__":study(sys.argv[1],sys.argv[2:] or ("a75","a77"),build=opening)

