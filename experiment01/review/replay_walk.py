"""Read-only, causal replay of recorded gait observations. Python standard library only."""
import argparse
import ast
import csv
import ctypes as ct
import hashlib
import json
import math
from pathlib import Path
import struct
import sys
import zipfile

D, P, I = ct.c_double, ct.c_void_p, ct.c_int
root=Path('experiment01')


def sha(data):
    return hashlib.sha256(data).hexdigest()


def load_matrix(archive, name, height, width):
    with archive.open(name + '.npy') as f:
        assert f.read(8)==b'\x93NUMPY\x01\x00'
        n=int.from_bytes(f.read(2),'little')
        meta=ast.literal_eval(f.read(n).decode('ascii'))
        assert meta==dict(descr='<f8',fortran_order=False,shape=(height,width))
        buf=bytearray(f.read())
        assert len(buf)==8*height*width
        return (D*(width*height)).from_buffer(buf)


def run(dll,local):
    assert __debug__ and sys.flags.isolated and sys.flags.no_site and sys.byteorder=="little"
    pkg=root/'release/night01_main'
    src=json.loads((pkg/'manifest.json').read_bytes())
    p=bytearray((pkg/'constants.bin').read_bytes())
    assert sha(p)==src['sha256']['constants.bin']
    assert sha((pkg/'controller.c').read_bytes())==src['sha256']['controller.c']
    constants=(D*src['doubles']).from_buffer(p)
    lib=ct.CDLL(str(dll.resolve()))
    lib.duck_reset.argtypes=[P]
    lib.duck_reset.restype=None
    lib.duck_check.argtypes=[P,I]
    lib.duck_step.argtypes=[P,P,P,P,I]
    assert lib.duck_check(constants,len(constants))==1
    manifest=json.loads((root/'checkpoints/formal01/manifest.json').read_bytes())['files']
    tests=[]
    with (root/'evidence/official01_replays.csv').open(encoding='utf-8-sig') as f:
        for r in csv.DictReader(f):
            if r['group'].split('-')[0] in {'skill','stress','rise'}:
                continue
            fn=Path('runs/official01/diagnostics')/(r['id']+'.npz')
            archived=fn.relative_to('runs').as_posix() in manifest
            if not archived and not local:
                continue
            assert fn==Path(r['path']) and sha(fn.read_bytes())==r['sha256']
            count=int(r['ticks'])
            with zipfile.ZipFile(fn) as data:
                y=load_matrix(data,'y',count,96)
                x=load_matrix(data,'input',count,44)
            state,obs,u=(D*4096)(),(D*61)(),(D*14)()
            lib.duck_reset(state)
            peak=0.
            for i in range(count):
                k=i*96
                ct.memmove(obs,ct.byref(y,(k+16)*8),34*8)
                for j in range(7):
                    obs[48+j]=0. if y[k+95]>=0 else ct.c_float(x[44*i+j]).value
                assert obs[48]==y[k+94]
                assert lib.duck_step(constants,state,obs,u,31)==0,(r['id'],i)
                for j in range(14):
                    # Independent history, next frame uses this build's actual raw output.
                    v=ct.c_float(u[j]).value
                    assert math.isfinite(v)
                    peak=max(peak,abs(v-y[k+50+j]))
                    obs[34+j]=v
            assert peak<=1.e-5 and int(state[0])==int(r['phase']) and int(state[9])==int(r['reason']),(fn,peak,state[0],state[9])
            tests.append(dict(id=r['id'],ticks=count,archived=archived,max_rad=peak))
    assert sha(p)==src['sha256']['constants.bin']
    print(json.dumps(dict(archived_only=not local,episodes=len(tests),frames=sum(t['ticks'] for t in tests),
        max_rad=max(t['max_rad'] for t in tests),cases=tests),indent=1))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('dll',type=Path)
    parser.add_argument('--local',action='store_true')
    args=parser.parse_args()
    run(args.dll,args.local)
