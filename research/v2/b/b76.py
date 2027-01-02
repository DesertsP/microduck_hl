"""Fixed B76 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='9f1cb750fe876178e492184825fa2b4bd1ca1a0b1c9a5bfc6a574f90ac9cc862'
K_SHA256='314316dc07d0bdeb1ec95d257bcaed0bcc482a46401718878c0324842c1a0ad0'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B76 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b76.json').read_bytes())
    if set(d)!={'B76'} or hashlib.sha256(struct.pack('<12d',*d['B76'])).hexdigest()!=K_SHA256:
        raise ValueError('B76 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
