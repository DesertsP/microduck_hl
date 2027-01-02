from .together import *
def build():
    return code().replace('    if(pitch+.065','''    /* A short second transfer is allowed only if recovery has stalled. */
    if(gains[5]>20 && !s[986] && age>=9 && age<=15 && pitch<-.032 && rate<.12)s[975]=1.;
    if(pitch+.065''').replace('age>=gains[5]', 'age>=(gains[5]>20?(s[975]?20:10):gains[5])')
if __name__=='__main__':
    cfg={'stock':[0]*6,'early':[14,.03,.12,-.12,-.08,10],
          'slow':[-14,.03,.12,-.12,-.08,10],
          'extend':[14,.03,.12,-.12,-.08,21],
          'short':[14,.03,.12,-.12,-.08,6],
          'delay':[16,.045,.12,-.12,-.08,10],
          'soft':[14,.03,.10,-.09,-.065,10]}
    launch('brake',keys_for('nnconfirm'),cfg,build(),10,'unified')
