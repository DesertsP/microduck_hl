"""Build isolated C variants from the pinned, authenticated q09 walk source."""
from pathlib import Path
import ctypes as ct
from sim.native import PKG,compile_text

ROOT=Path(__file__).resolve().parent
KNOBS={"smooth":(.029,0.,0.),"ramp":(.029,.045,0.),"sense":(.029,.045,1.),
       "trim":(.016,.061,.7),"fast":(.012,0.,0.),"wide":(.047,.060,0.)}

def source(name):
    width,ramp,sense=KNOBS[name]
    src=(PKG/"controller.c").read_text(encoding="utf8")
    def patch(before,after):
        nonlocal src
        assert src.count(before)==1,before
        src=src.replace(before,after)
    pre=f"#define REV_WIDTH {width}\n#define REV_RAMP {ramp}\n#define REV_SENSE {sense}\n"
    mark="static int omnistep("
    patch(mark,pre+(ROOT/"reverse.c").read_text(encoding="utf8")+"\n"+mark)
    patch("vx<-.04?-p[9]","vx<-.02?-p[9]*rev_comp(vx)")
    patch("if(vx<-.04)turn+=p[11];","if(vx<-.02)turn+=p[11]*rev_comp(vx);")
    patch("""if(vx<-.035 && ax<.145 && ay<.04){
            double f=1.-ax/.145;
            vx-=p[49]*f;
        }""","""if(vx<-.02){
            vx=rev_speed(vx,ay,p[49]);
            rev_start(&vx,&vy,x[0],phase,x+3,o[3],o[2]*o[4]-o[1]*o[5]);
        }""")
    return src

def install(bench,name):
    lib=ct.CDLL(str(compile_text("rev_"+name,source(name))))
    bench.policies[name]=lib.control
    return lib

