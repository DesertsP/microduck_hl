"""Use matching development groups and physical run hashes. Report joint
ablations without treating inherited non-activations as simulator calls.
"""
from .summary import review,rows_of,HERE
from .archive import reduce,create
from io import StringIO
from contextlib import redirect_stdout
import sys

def main(num,*names):
    groups=[g+num for g in names]
    for g in groups:reduce(g)
    buf=StringIO()
    with redirect_stdout(buf):review(groups)
    print(buf.getvalue())
    create(HERE/'evidence'/('b'+num+'-series.txt'),buf.getvalue().encode())
if __name__=='__main__':main(*sys.argv[1:])
