"""Fixed B84 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='1b36de192eacb41f66b0a35377f2d9a54b2fa53b7054ab42c015064e007bce87'
K_SHA256='9571df8295b536f22d6934d5ed45e5587f85a09021b2e0c80f9688a163632588'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B84 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b84.json').read_bytes())
    if set(d)!={'B84'} or hashlib.sha256(struct.pack('<12d',*d['B84'])).hexdigest()!=K_SHA256:
        raise ValueError('B84 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
