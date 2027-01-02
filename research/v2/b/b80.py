"""Fixed B80 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='ada80d5612e3c7c9eb3b1579e1b19c33d486eefe808663dad40beb02b3a05a1e'
K_SHA256='a36e8bfaabf11c7b4da5a28de3866c96276d4374d9f1d12ec1e01b9a67ca65ee'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B80 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b80.json').read_bytes())
    if set(d)!={'B80'} or hashlib.sha256(struct.pack('<12d',*d['B80'])).hexdigest()!=K_SHA256:
        raise ValueError('B80 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
