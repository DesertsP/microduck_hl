"""Lock one complete C program and one 12-coefficient array by digest."""
from .policy import HERE
from .screen import OUT,digest
import gzip,json,struct,sys
def pin(number,source,selection):
    mod='b'+number
    path=OUT/source
    cfg=json.loads((path/'design.json').read_bytes())
    code=gzip.decompress((path/'program.c.gz').read_bytes())
    assert digest(code)==cfg['source']
    return pin_text(number,code,cfg['variants'][selection])
def pin_text(number,code,k):
    mod='b'+str(number)
    table=HERE/'evidence/programs'/f"{digest(code)[:16]}.c.gz"
    if not table.exists():
        with table.open('xb') as f:f.write(gzip.compress(code,compresslevel=9,mtime=0))
    assert gzip.decompress(table.read_bytes())==code
    csum=digest(code);ksum=digest(struct.pack('<12d',*k))
    args=json.dumps({mod.upper():k},separators=(',',':'))+'\n'
    text=(HERE/'b30.py').read_text(encoding='utf8').replace('conservative B30',mod.upper()).replace('b30',mod).replace('B30',mod.upper())
    import re
    text=re.sub("C_SHA256='.*'","C_SHA256='"+csum+"'",text)
    text=re.sub("K_SHA256='.*'","K_SHA256='"+ksum+"'",text)
    for ext,body in [('json',args),('py',text)]:
        file=HERE/f"{mod}.{ext}"
        if file.exists():assert file.read_bytes()==body.encode()
        else:
            with file.open('xb') as f:f.write(body.encode())
    print(mod,csum,ksum,flush=True)
if __name__=='__main__':pin(*sys.argv[1:])
