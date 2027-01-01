from .safeguard import *
from .finalsuite import metadata
def selected():
    s=compose().replace('    if(brake)idle=1;','''    /* During a guarded return use the high-priority balancing regime
       on an incipient slip. The fresh user command remains authoritative. */
    int returning=s[3600]==3.;
    if(brake||returning)idle=1;''')
    s=s.replace('brake?(-1.0):k[23]','brake?(-1.0):returning?(-.5):k[23]')
    s=s.replace('    if(s[3600]==3.)threshold=1.5;','')
    assert 'returning?(-.5)' in s
    return s
if __name__=='__main__':
    src=selected()
    print(metadata(src)['controller'],contracts(src),flush=True)
    batch('final_dev',src,tasks(8280000,864),8)
    verify('final_fault','final_dev',src)

