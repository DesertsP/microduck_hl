"""Fixed B55 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='0c7dd7c46a54b77967b037965f4a10f66a0447b8dec6486d68d78fd7dcce7213'
K_SHA256='314316dc07d0bdeb1ec95d257bcaed0bcc482a46401718878c0324842c1a0ad0'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B55 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b55.json').read_bytes())
    if set(d)!={'B55'} or hashlib.sha256(struct.pack('<12d',*d['B55'])).hexdigest()!=K_SHA256:
        raise ValueError('B55 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
