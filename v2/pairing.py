"""Pair separately developed observers in a single pure C controller.
The 12 parameters always belong to the primary, the handoff packages are
compiled into the archived source. Their gains never vary at test time.
"""
import sys,gzip,json
from . import trial as t,assemble,straight_stop
from .b import b43,b44,b45

A59='3c7687dd772e85276c01fec8bbbb7f940a413896640184c186675d2ec98d6b79'
def add_stop(primary,tag):
    packet=gzip.decompress((t.ROOT/'v2/cross_inputs/a59-3c7687dd772e.c.gz').read_bytes())
    assert t.sha(packet)==A59
    k=[.35,2.1,.11,.18,2.05,.055,.55,30.,.104,.72,.32,.055]
    assert tag=='m00'
    return straight_stop.with_brake(primary,packet.decode(),k)
def pair(name,family,actor,stop=None):
    meta=dict(family=family,actor=actor,after=stop)
    if family in ('B43','B44','B45'):
        m={'B43':b43,'B44':b44,'B45':b45}[family]
        s=m.source()
        k=m.variants()[actor]
    else:
        e=t.OUT/family
        d=json.loads((e/'design.json').read_bytes())
        s=(e/'source.c').read_text('utf8')
        assert t.sha(s.encode())==d['controller'] and d['stage']=='development_replay'
        k=d['variants'][actor]
        meta.update(post='B43',post_source=b43.C_SHA256,base=d['controller'])
        s=assemble.with_b30(s,b43)
    if stop:
        meta['brake_sha']=A59
        s=add_stop(s,stop)
    assemble.package(t.OUT/'proposals'/name,s,name,k,meta)
if __name__=='__main__':pair(*sys.argv[1:])
