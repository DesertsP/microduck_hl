"""Paired stress scans and larger development samples for A only."""
from .balanced import *
from .pressure import init_panel
from .records import all_records,signals

def gate_data():
    data=pack(OUT/"a10"/"balance1.npz")
    return data

def fixed():
    return {
      'ab0':[.095,.04,1.,.14,.14,.18,400,1.,.12,.72,1.,.12],
      'ab1':[1.,.04,1.,.18,.18,.18,400,.105,.12,.72,1.,.12],
      'ab2':[.095,.04,1.,.14,.14,.18,400,.105,.12,.72,1.,.12],
      'ab3':[.10,.045,1.,.14,.14,.18,400,.11,.115,.72,1.,.12],
      'ab4':[.105,.04,1.,.17,.17,.18,400,.105,.10,.72,.8,.12],
    }

def sparse(ref,th=.095,post=.095):
    return [key(r) for r in read(ref) if r['motion']>th-.004 or r['lean']>post-.004
            or ((r['drops']>0) and (r['motion']>th-.02 or r["lean"]>post-.02))]
if __name__=='__main__':
    name,ref=sys.argv[1:3]
    xx=gate_data()
    run(name,fixed(),sparse(ref),source(xx,'guard.c'),initializer=init_panel,
        extra={'data_sha':sha(xx)})
    summarize(name,ref)
