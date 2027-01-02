"""Fixed B81 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='ada80d5612e3c7c9eb3b1579e1b19c33d486eefe808663dad40beb02b3a05a1e'
K_SHA256='642a7b158b7d8ee54b0ea5b9041e9185d980622456d069d1d9663af87bccf430'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B81 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b81.json').read_bytes())
    if set(d)!={'B81'} or hashlib.sha256(struct.pack('<12d',*d['B81'])).hexdigest()!=K_SHA256:
        raise ValueError('B81 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
