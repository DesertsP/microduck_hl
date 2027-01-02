"""Try research-only replacements independently from the default integration."""
from . import screen, policy
import argparse,json
from pathlib import Path

def generate(gain='gain.h',forecast='prognosis.h',veto='inertia.h',controller='balance.c',adjunct=None):
    h=policy.HERE
    text=policy.base_source()
    for base,chosen in [('gain.h',gain),('prognosis.h',forecast),('inertia.h',veto)]:
        if chosen==base:continue
        old=(h/base).read_text(encoding='utf8')
        assert text.count(old)==1
        text=text.replace(old,(h/chosen).read_text(encoding='utf8'))
    if controller!='balance.c':
        control=(h/controller).read_text(encoding='utf8')
        text=text[:text.index('/* Route B.')]+control.replace('API int screen_b(', (h/veto).read_text(encoding='utf8')+'\nAPI int screen_b(')
    if adjunct:
        extra='\n'.join((h/f).read_text(encoding='utf8') for f in adjunct.split(','))
        text=text.replace('static double kb[12];',extra+'\nstatic double kb[12];')
    return text

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('name');p.add_argument('--base',default='baseline')
    p.add_argument('--config',type=Path,required=True)
    p.add_argument('--workers',type=int,default=5);p.add_argument('--full',action='store_true')
    p.add_argument('--match',default='')
    p.add_argument('--gain',default='gain.h');p.add_argument('--forecast',default='prognosis.h')
    p.add_argument('--veto',default='inertia.h');p.add_argument('--controller',default='balance.c')
    p.add_argument('--adjunct')
    a=p.parse_args()
    src=generate(a.gain,a.forecast,a.veto,a.controller,a.adjunct)
    cfg=json.loads(a.config.read_bytes())
    if a.base.startswith('bank_'):
        from .pressure import run_bank
        run_bank(a.name,a.base,src,cfg,a.workers,a.full)
    else:screen.run(a.name,cfg,src,a.base,a.workers,a.full,a.match)

