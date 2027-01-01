"""Assemble the servo callback and explicit supervised task API."""
from .switch import *
from .braking import brake
from .recovery import service,batch,tasks
def fused(cut=5.35,stop=-1.,moving=None):
    # The selector runs once, when the protected episode is armed.
    table=np.vstack([learned('care3'),learned('care2')])
    pose_c=fixed(table).replace('rows[5][18]','rows[10][18]')
    src=dynamic(extra=pose_c)
    src=rendered(src,cut)
    src=brake(src,stop)
    if moving is not None:
        src=src.replace('double threshold=k[1]+k[14+sector];',f'''double threshold=k[1]+k[14+sector];
    if(s[3600]==3.)threshold={moving};''')
    return locked(src,FORECAST)
def rendered(src,cut):
    src=src.replace('static int step_r(',render_tree('chooser','choose_r')+'static int step_r(')
    src=src.replace('s[3510]=collapse_r(y);','s[3510]=collapse_r(y);s[3511]=choose_r(y);')
    src=src.replace('a[8]=sector+1.;a[9]=sign;',f'''a[8]=sector+1.;a[9]=sign;
        a[10]=(sector==1||((sector==2||sector==3)&&s[3511]>{cut}))?5.:0.;''')
    return src.replace('protect_params(k,(int)a[8]-1)','protect_params(k,(int)a[8]-1+(int)a[10])')
if __name__=='__main__':
    src=fused()
    batch('reentry',src,tasks(8173000,1296),8)
    execute('precheck',grid(8192000,1728,[.20,.33,.42,.51,.6,.71]),['base','test'],['full','walk'],9,src)
    analyze('precheck')

