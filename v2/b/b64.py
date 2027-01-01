"""Fixed B64 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='2fea871377fc584bca29ea2ccf2cd6db24b9f818e514a1063d57b341ec5f5f62'
K_SHA256='9d6d27cf0a7618f6d31563e02bdd2d0034cb258b4e9fc6d4a2f033b92a60a410'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B64 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b64.json').read_bytes())
    if set(d)!={'B64'} or hashlib.sha256(struct.pack('<12d',*d['B64'])).hexdigest()!=K_SHA256:
        raise ValueError('B64 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
