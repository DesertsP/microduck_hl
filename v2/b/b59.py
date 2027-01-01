"""Fixed B59 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='16b6fadc4d909a5a6e10e0dcdf397a70895a95e42b1628443a1e91191d702249'
K_SHA256='314316dc07d0bdeb1ec95d257bcaed0bcc482a46401718878c0324842c1a0ad0'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B59 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b59.json').read_bytes())
    if set(d)!={'B59'} or hashlib.sha256(struct.pack('<12d',*d['B59'])).hexdigest()!=K_SHA256:
        raise ValueError('B59 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
