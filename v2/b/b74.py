"""Fixed B74 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='838aba74ce089c1677eb8655bd2503db729e88a65b3342cb555f5e7cd5f5280a'
K_SHA256='d8f5c30921753c748ba7b5f27f9c59b2e0df21348c0ec9899e926d9547908559'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B74 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b74.json').read_bytes())
    if set(d)!={'B74'} or hashlib.sha256(struct.pack('<12d',*d['B74'])).hexdigest()!=K_SHA256:
        raise ValueError('B74 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
