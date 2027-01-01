"""Fixed B66 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='2fea871377fc584bca29ea2ccf2cd6db24b9f818e514a1063d57b341ec5f5f62'
K_SHA256='21f4152d909356b2d525471172b557be4c958d7ad5e5339fa6c541f5910dc497'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B66 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b66.json').read_bytes())
    if set(d)!={'B66'} or hashlib.sha256(struct.pack('<12d',*d['B66'])).hexdigest()!=K_SHA256:
        raise ValueError('B66 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
