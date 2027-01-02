"""Early or reactive gain-scheduled control, alone and after transfer."""
from .basic import *
def arm(start=52,base=.50,peak=.9,table=0,horizon=.07,risk=.06,history=.0,head=.7,duration=34):
    return [start,horizon,risk,peak,.085,base,table,.93,history,10,duration,1,head,.37]
def tests():
    opt={}
    for j,(start,steady,strong,table,hist) in enumerate([
        (42,.0,1,0,0),(42,.5,.9,0,0),(45,.85,1,0,0),(70,.65,.9,1,0),
        (48,.9,1,0,.85),(48,.32,.65,0,.65),(72,.38,.92,0,.3),(55,.0,.66,1,.5)]):
        a=arm(start,steady,strong,table,history=hist)
        b=arm(0,.16,.75,table,history=hist)
        opt[f'A{j}']=a+[0.]*14
        if j in (0,1,2,4,5):opt[f'B{j}']=a+b
    opt['Bonly']=[0.]*14+arm(0,.10,.85,history=.5)
    return opt
if __name__=='__main__':
    tag,n=sys.argv[1:]
    run(tag,subset('bank01'),tests(),int(n),ref='bank01',module='linear.c')
