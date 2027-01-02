"""Fixed B50 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='1214982216eef05551792d81ab00578af758bdb9affdd835b5f7d2b45b75ab79'
K_SHA256='314316dc07d0bdeb1ec95d257bcaed0bcc482a46401718878c0324842c1a0ad0'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B50 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b50.json').read_bytes())
    if set(d)!={'B50'} or hashlib.sha256(struct.pack('<12d',*d['B50'])).hexdigest()!=K_SHA256:
        raise ValueError('B50 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
