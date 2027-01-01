"""Fixed B85 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='1b36de192eacb41f66b0a35377f2d9a54b2fa53b7054ab42c015064e007bce87'
K_SHA256='8a3ba3cc22b0b5974602e1504e66df838e686d90de825aa25d4c3362e07ef0f9'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B85 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b85.json').read_bytes())
    if set(d)!={'B85'} or hashlib.sha256(struct.pack('<12d',*d['B85'])).hexdigest()!=K_SHA256:
        raise ValueError('B85 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
