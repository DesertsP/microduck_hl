"""Short inertial intervention. Compare early, late and angle-triggered braking.
Same commands and physical dynamics. No knowledge of delays or support truth."""
import sys
from . import coast, composition, decelerate as decel, direction, transfer


def inject(code):
    token = "                    if(mode>=12){"
    assert code.count(token) == 1
    return code.replace(token, """
                    if(mode>=24){
                        int idx=mode-24;
                        /* Apply a brief stabilising correction before the delayed
                           pose catches up. Do not keep forcing a step once safe. */
                        double a0=idx%3==0?.32:(idx%3==1?.67:.94);
                        int kind=idx/3;
                        double k=kind%3==0?1.:(kind%3==1?3.:6.);
                        double scale=bound((k+2.-t)/2.,0.,1.);
                        double g=bound((angle-.029)*25.,0.,1.);
                        if(kind>=3){
                            double exp=bound((fabs(o[3]+.075*o[1])-.024)*24.,0.,1.);
                            if(exp>g)g=exp;
                        }
                        weight=a0*scale;
                        if(g>weight)weight=g;
                    }else if(mode>=12){""")


def init(group):
    transfer.init("11-1:5")
    decel.sim = transfer.sim
    f = direction.library(inject(coast.source(composition.source())), "pulse").control
    v = [0,2,3,10,*range(24,42)] if group=="pulse" else list(map(int,group.split(",")))
    decel.actors = {str(m):(f,coast.choose("11-1:3+4",m,"orig")) for m in v}


if __name__ == "__main__":
    decel.init=init
    decel.run(*sys.argv[1:4],*map(int,sys.argv[4:]))
