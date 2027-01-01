from .anchored import *
import itertools
def grid():
    return {str(i):[*a,.052,b,d] for i,(a,b,d) in enumerate(itertools.product(
        itertools.product([-.2,0,.16,.29],[-.25,-.1,.12,.24],[-.22,-.10,.0,.10,.22]),[0,.28],[9,18]))}
if __name__=="__main__":test(*read(sys.argv[1:]),grid())
