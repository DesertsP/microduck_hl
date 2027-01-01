"""Fixed B54 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='d045b3ffbea3329cde6b1dd55366b4411a217f9284b2d4f25bd58662b930a0f4'
K_SHA256='95c4071ed82905ccd4764c16493a56649eb9fa0928860f86c7d3cfb341349425'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B54 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b54.json').read_bytes())
    if set(d)!={'B54'} or hashlib.sha256(struct.pack('<12d',*d['B54'])).hexdigest()!=K_SHA256:
        raise ValueError('B54 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
