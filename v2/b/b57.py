"""Fixed B57 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='d6d72d7b88f6afdf774a56e94f7041ea1ed4f073a3164d51519a6bfb3e8bfd81'
K_SHA256='314316dc07d0bdeb1ec95d257bcaed0bcc482a46401718878c0324842c1a0ad0'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B57 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b57.json').read_bytes())
    if set(d)!={'B57'} or hashlib.sha256(struct.pack('<12d',*d['B57'])).hexdigest()!=K_SHA256:
        raise ValueError('B57 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
