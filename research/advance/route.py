from .phase import *
C_EXTRA={30:(.32,-1.3,2.),31:(.28,-1.,2.),32:(.34,-1.,2.),
        34:(.22,-1.,1.2),35:(.21,-1.,.8),36:(.29,-1.3,1.),37:(.24,-1.2,.8),
        38:(.18,-.55,.9),39:(.019,-.09,.09),40:(.18,-.9,.9),41:(.019,-.09,.09),42:(.18,-.9,.9),
        43:(.12,-.65,.72),44:(.12,-.65,.72),45:(.08,-.36,.36),46:(.07,-.24,.32)}
def joint(model='s2_3'):
    m,k=configurations(model)[4]
    k[33]=1.
    return m,k
def contract(ranges,f):
    return {i:(sig*f,a,b) for i,(sig,a,b) in ranges.items()}
def benchmark(name,seed,n,workers):
    suite.execute(name,grid(seed,n,LEVELS),['base','execution'],['full'],workers,restore())
if __name__=='__main__':
    benchmark('wide',91040000,1296,4)
    evolve('joint1',joint(),contract(DEFAULT|WALK,.68)|C_EXTRA,55,144,14,5,804,'wide')
    race('joint1check',[get('joint1',i) for i in (10,20,30,40,54)]+[joint()],[0.]+LEVELS,6)

