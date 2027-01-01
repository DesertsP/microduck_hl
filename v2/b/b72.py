"""Fixed B72 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='47f41b443a6ba2a3f75a25515b74e6d807c747d5dc9ff21e8e339e9b35bf5abe'
K_SHA256='44fa4edd1b8dc21d9d5e347c24e513600a244e2c15a5f2ef734fa83ad1c70f77'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B72 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b72.json').read_bytes())
    if set(d)!={'B72'} or hashlib.sha256(struct.pack('<12d',*d['B72'])).hexdigest()!=K_SHA256:
        raise ValueError('B72 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
