"""Fixed B52 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='d045b3ffbea3329cde6b1dd55366b4411a217f9284b2d4f25bd58662b930a0f4'
K_SHA256='361875964d3f5413e960c61e9d2d251dc843f517f21415d54113aa02772d8bcb'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B52 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b52.json').read_bytes())
    if set(d)!={'B52'} or hashlib.sha256(struct.pack('<12d',*d['B52'])).hexdigest()!=K_SHA256:
        raise ValueError('B52 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
