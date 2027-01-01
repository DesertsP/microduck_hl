"""Fixed B65 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='2fea871377fc584bca29ea2ccf2cd6db24b9f818e514a1063d57b341ec5f5f62'
K_SHA256='1540f2d9faaaf75103187daff783de4ef492aeb54f3c727cb832426ce00b19ee'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B65 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b65.json').read_bytes())
    if set(d)!={'B65'} or hashlib.sha256(struct.pack('<12d',*d['B65'])).hexdigest()!=K_SHA256:
        raise ValueError('B65 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
