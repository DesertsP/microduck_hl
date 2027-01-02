"""Fixed B68 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='c6319b0195b9d00082b8e09292374f561fbce36c3e664e2b8f23784fbc50abd4'
K_SHA256='4ea301f9f0aa814dee1f62b4914f5e3b24701ca2df75f28012e630ec6b9293e3'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B68 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b68.json').read_bytes())
    if set(d)!={'B68'} or hashlib.sha256(struct.pack('<12d',*d['B68'])).hexdigest()!=K_SHA256:
        raise ValueError('B68 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
