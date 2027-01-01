"""Fixed B62 artifact. Does not depend on policy.source() or a search path."""
from pathlib import Path
import hashlib, struct, gzip, json
HERE=Path(__file__).resolve().parent
C_SHA256='cff8f526319f23879ae4210e14d27baaaabb7dce6c91c9aef809ed0c4d7c624d'
K_SHA256='8bc832ea109dcc74490dcc1224ec1c39ee02129472c4e8fc408fc00562b89ada'
def source():
    b=gzip.decompress((HERE/'evidence/programs'/f'{C_SHA256[:16]}.c.gz').read_bytes())
    if hashlib.sha256(b).hexdigest()!=C_SHA256:raise ValueError('B62 controller mismatch')
    return b.decode('utf8')
def variants():
    d=json.loads((HERE/'b62.json').read_bytes())
    if set(d)!={'B62'} or hashlib.sha256(struct.pack('<12d',*d['B62'])).hexdigest()!=K_SHA256:
        raise ValueError('B62 coefficients mismatch')
    return d
if __name__=='__main__':
    print('C',len(source().encode()),C_SHA256)
    print('12 little-endian float64',variants(),K_SHA256)
