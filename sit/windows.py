from .bench import *
if __name__=="__main__":
    cfg={"stock":[0]*6,"two":[.2,-.1,-.08,.063,.12,8],"tight":[.2,-.1,-.08,.074,.12,8],"late":[0,0,0,2,0,8]}
    launch("windows",design(9913000,80),cfg,(HERE/"window.c").read_text(),12)
