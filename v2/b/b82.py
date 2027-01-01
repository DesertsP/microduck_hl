"""Fixed B82 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='ada80d5612e3c7c9eb3b1579e1b19c33d486eefe808663dad40beb02b3a05a1e'
K_SHA256='78142ae5e7bf543c5cd6263f9b6f5c804bffe6fb44d44cfcb3f49c190adeac8a'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B82 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b82.json').read_bytes())
    if set(d)!={'B82'} or hashlib.sha256(struct.pack('<12d',*d['B82'])).hexdigest()!=K_SHA256:
        raise ValueError('B82 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
