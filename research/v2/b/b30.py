"""Fixed conservative B30 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='9cb8428acdc079c7f2e21ab511227e928b44e7bb505fceb7eaf57b47b8860dca'
K_SHA256='08d0d8dc5cca003d45a2ed844d160b1191420debb8761e964b9436306b8c8bd9'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B30 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b30.json').read_bytes())
    if set(d)!={'B30'} or hashlib.sha256(struct.pack('<12d',*d['B30'])).hexdigest()!=K_SHA256:
        raise ValueError('B30 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
