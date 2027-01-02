"""Fixed B71 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='47f41b443a6ba2a3f75a25515b74e6d807c747d5dc9ff21e8e339e9b35bf5abe'
K_SHA256='4ea301f9f0aa814dee1f62b4914f5e3b24701ca2df75f28012e630ec6b9293e3'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B71 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b71.json').read_bytes())
    if set(d)!={'B71'} or hashlib.sha256(struct.pack('<12d',*d['B71'])).hexdigest()!=K_SHA256:
        raise ValueError('B71 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
