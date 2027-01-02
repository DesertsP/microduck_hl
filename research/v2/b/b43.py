"""Fixed B43 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='07ef58e46abccd94500644e691babb16a852d60db79f562489ded26acfaa455d'
K_SHA256='7a8bfb29a66f25a88acd3e44039d535bc0665f179811ea858a34893a69bf5d24'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B43 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b43.json').read_bytes())
    if set(d)!={'B43'} or hashlib.sha256(struct.pack('<12d',*d['B43'])).hexdigest()!=K_SHA256:
        raise ValueError('B43 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
