"""Downselect by development bank. New machines reserved for selection."""
from .crosscheck import *
from . import posture
def panel(which,n):
    if which=='joint':
        while not (OUT/'joined01'/'end.json').exists():time.sleep(8)
        opts=ranked('joined01',[5,8,11,13,15])
        opts['p12']=posture.first()['p12']
        run('joincheck01',[k for k,g in read('bank02',OUT)],opts,n,ref='bank02',module='reflex2.c')
    elif which=='prefix':
        from . import process
        while not (OUT/'prefix01'/'end.json').exists():time.sleep(12)
        import subprocess
        subprocess.run([sys.executable,'-B','-u','-m','brake.process','prefix01','sensitivity04',str(n)],check=True)
if __name__=='__main__':panel(sys.argv[1],int(sys.argv[2]))
