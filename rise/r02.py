"""One exploratory post-R01 round. Read only dev and cross, never check."""
from . import run as runner
from .lab import Lab,HERE,native,ct,json,BASE
from .summarize import read

class R02(Lab):
    def __init__(self):
        super().__init__()
        c=(native.PKG/"controller.c").read_text()+"\n"+(HERE/"rise.c").read_text().replace("API int replay(","API int r01_replay(")+"\n"+(HERE/"r02.c").read_text()
        self.ctrl=ct.CDLL(str(native.compile_text("seat2",c)))
        self.ctrl.configure.argtypes=[ct.c_void_p]
        self.ctrl.configure.restype=None
        self.ctrl.set_blend.argtypes=[ct.c_double]
        self.ctrl.set_blend.restype=None
    def run(self,*args,g,**kwargs):
        self.ctrl.set_blend(g[-1])
        return super().run(*args,g=g[:-1],**kwargs)

def init02():
    runner.lab=R02()

def subset():
    cases=[]
    for key in ("dev","cross"):
        groups,design,_=read(key)
        for j,(g,c) in enumerate(zip(groups,design["cases"])):
            if j%23==0 or any(not r["ok"] or r["pitch600"]>5.0 for r in g):
                cases.append(c)
    return cases

if __name__=="__main__":
    k=[0,.054,0,0,-1,.038]
    runner.init=init02
    runner.trial("r02",subset(),dict(q09=BASE+[0],k54=k+[0],early25=k+[.25],early55=k+[.55]),workers=3)
