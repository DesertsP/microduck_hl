"""Build only a local C source. No service, deployment or transport."""
from pathlib import Path
import hashlib,json
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
def sha(src):return hashlib.sha256(src.encode()).hexdigest()
def field():
    root=ROOT/'v2/g37/unified'
    h,k=json.loads((root/'lock.json').read_bytes())['sources']['merged']
    src=(root/'merged.c').read_text()
    assert sha(src)==h=='ce4c159d0d12ab028a59f129b3de14a4c1a5072f70d1dcba423aa2796d8041c5'
    sig='API int duck_step(const double*p,double*s,const double*o,double*u,int flags)'
    src=src.replace(sig+'{',sig+';\nstatic int core_step(const double*p,double*s,const double*o,double*u,int flags){')
    src=src.replace('static double kb[12];\nAPI void tune(const double*k){memcpy(kb,k,sizeof(kb));}', 'static const double kb[12]={'+','.join(map(str,k))+'};')
    src=src.replace('API int adaptive(const double*p,double*s,const double*o,double*u){',sig+'''{
    if(s[0]!=NORMAL || !check_input(o,flags) || s[900]>0.)
        return core_step(p,s,o,u,flags);''')
    src=src.replace('int ret=control(p,s,pulse?mapped:o,u);','int ret=core_step(p,s,pulse?mapped:o,u,flags);')
    assert sha(src)=='23a8f4b16298b00ddeb87424b20d08119972c7d048b4a936a4085309e9491f1c'
    return src
def build(version=6):
    raw=field()
    d=json.loads((ROOT/f'sit/confirm{version}.json').read_bytes())
    part=(ROOT/f'sit/confirm{version}/assist.c').read_text()
    assert sha(part)==d['sha'] and version in (5,6)
    if version==6:assert d['params']==[1,0,.05,14,1,1]
    params='static const double gains[6]={'+','.join(map(str,d['params']))+'};\n'
    # Preserve all of duck_action, including flags, bounds, lockout and slot guards.
    entry='API int duck_action('
    assert raw.count(entry)==1
    return raw.replace(entry,'static int field_action(')+'\n'+params+part+'''
API int duck_action(const double*p,double*s,const double*o,double*u,int flags,int slot){
    int t=(int)s[901];
    int rc=field_action(p,s,o,u,flags,slot);
    if(rc || slot!=SITSTAND || t<100)return rc;
    return assist(p,s,t,o,u);
}
'''
if __name__=='__main__':
    dst=ROOT/'local/q13'
    dst.mkdir(parents=True,exist_ok=True)
    code=build()
    with (dst/'native_walk.c').open('x',newline='\n') as f:f.write(code)
    print(sha(code))
