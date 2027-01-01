"""Fixed B39 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='b6208125d2666a171f0897a1ed23c657c8daa1cc5d25dd06c9b0b7d1d4da2f02'
K_SHA256='b2e201449d0c3ffccbc9594ce66b0ee7887a38b0ad050f01ceead06c8c1243f1'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B39 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b39.json').read_bytes())
    if set(d)!={'B39'} or hashlib.sha256(struct.pack('<12d',*d['B39'])).hexdigest()!=K_SHA256:
        raise ValueError('B39 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
