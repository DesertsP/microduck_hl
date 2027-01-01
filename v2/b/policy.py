"""V2 route B. Concatenate the immutable q09 source with the balance extension."""
from pathlib import Path
from sim.native import PKG,verify
HERE=Path(__file__).parent

def base_source():
    verify()
    start='\n'.join(f.read_text(encoding='utf8') for f in (
        PKG/'controller.c',HERE/'support.h',HERE/'gain.h',HERE/'forecast.h',HERE/'prognosis.h'))
    ctrl=(HERE/'balance.c').read_text(encoding='utf8')
    return start+'\n'+ctrl.replace('API int screen_b(', (HERE/'inertia.h').read_text(encoding='utf8')+'\nAPI int screen_b(')


def source():
    from .b50 import source as fixed
    return fixed()

