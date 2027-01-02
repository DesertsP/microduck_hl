"""Fixed B67 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='c6319b0195b9d00082b8e09292374f561fbce36c3e664e2b8f23784fbc50abd4'
K_SHA256='baaf52d2c0fd87e8729eb0583e8b1b4962fdd0d36d191f35d0e70c47263c8db2'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B67 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b67.json').read_bytes())
    if set(d)!={'B67'} or hashlib.sha256(struct.pack('<12d',*d['B67'])).hexdigest()!=K_SHA256:
        raise ValueError('B67 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
