"""Fixed B83 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='1b36de192eacb41f66b0a35377f2d9a54b2fa53b7054ab42c015064e007bce87'
K_SHA256='92bf60a0f1b91cf1eedee32a1746de324496138bbcb0262990c04fab6541f153'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B83 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b83.json').read_bytes())
    if set(d)!={'B83'} or hashlib.sha256(struct.pack('<12d',*d['B83'])).hexdigest()!=K_SHA256:
        raise ValueError('B83 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
