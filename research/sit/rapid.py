from .qpanel import *
if __name__=='__main__':
    cfg={'stock':[0]*6,'control':[0,0,0,4,0,16]}
    for name,wave in [('m',[.2,-.1,-.08,.12]),('h',[.29,-.25,-.22,.28]),('s',[.1,-.06,-.04,.09])]:
        for cut in (.07,.10):
            cfg[name+str(cut)]=[*wave[:3],cut,wave[3],14]
    launch('rapid',panel(9931000,32),cfg,(HERE/'rapid.c').read_text(),12,'unified')
