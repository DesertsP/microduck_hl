"""Fixed B41 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='fb5f3ac6f1bd407bdfcfc8d6db22eac77a1ec60cfb0d37d9a464473e005d786b'
K_SHA256='9f5e15366ad904b9e16c9662efd4532f82bdfc95feb94cae8157045edf515f4f'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B41 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b41.json').read_bytes())
    if set(d)!={'B41'} or hashlib.sha256(struct.pack('<12d',*d['B41'])).hexdigest()!=K_SHA256:
        raise ValueError('B41 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
