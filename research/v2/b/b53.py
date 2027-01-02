"""Fixed B53 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='d045b3ffbea3329cde6b1dd55366b4411a217f9284b2d4f25bd58662b930a0f4'
K_SHA256='7b65575f049e5bacc5e7cb66c95893ccfa9d8c2a43862cf2ee28f08a5a28d69a'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B53 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b53.json').read_bytes())
    if set(d)!={'B53'} or hashlib.sha256(struct.pack('<12d',*d['B53'])).hexdigest()!=K_SHA256:
        raise ValueError('B53 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
