"""Contract-only checks on development data. Does not select or publish a lock."""
from .freeze import *
from . import continuation as T
from .crosscheck import ranked
def trial(task):
    k=ranked('pulse01',[4])['B4']
    body=assemble('reflex3.c')
    src=H.code(k,body)
    assert 'set_br(' not in src and 'onnx' not in body.lower()
    with patch.object(T,'setup_locked',lambda lock,profile:H.setup(profile,k,body)):
        T.init_extra(None,task)
    if task=='next':
        print('contract',J.E.verify(src)['task'],verify_callbacks(H.lib,k),flush=True)
    for ix,key in enumerate(T.make_keys(14160000,1,task)):
        _,g=T.assess(key)
        print(task,ix,g['locked']['tilt_peak'],g['locked'].get('response'),flush=True)
if __name__=='__main__':trial(sys.argv[1])
