"""Fixed B63 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='cff8f526319f23879ae4210e14d27baaaabb7dce6c91c9aef809ed0c4d7c624d'
K_SHA256='5a8a71803a3d4be7909e213f13aef12c3448b59ca280ca5296326f6049d9f559'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B63 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b63.json').read_bytes())
    if set(d)!={'B63'} or hashlib.sha256(struct.pack('<12d',*d['B63'])).hexdigest()!=K_SHA256:
        raise ValueError('B63 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
