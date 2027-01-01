"""One-process dev counterexamples without starting external work pools."""
from . import trial as t,check
import sys,json,subprocess,time

def main(dest,pick,*names):
    bank=t.OUT/pick
    d,g,c=check.read(bank)
    assert d['stage']=='development' and not d['extended']
    key=(9665665,'short20','patch','base')
    if names and names[0]=='--mat':
        key=(9665508,'short20','mat','base')
        names=names[1:]
    reference=g[key]['code']
    rows={}
    for name in names:
        path=t.OUT/'proposals'/name
        k=json.loads((path/'knobs.json').read_bytes())
        src=(path/'source.c').read_text('utf8')
        assert list(k)==[name] and t.sha(src.encode())==json.loads((path/'proposal.json').read_bytes())['source']
        t.initialize(src,k,None,False)
        r=t.work(key)[0]
        diff=check.pair(reference,r)
        rows[name]=dict(knobs=k[name],source=t.sha(src.encode()),outcome=r,delta=diff)
        print(name,r['first_trigger'],r['hard'],round(r['slip_mm'],2),diff['new_hard'],flush=True)
    record=dict(created=time.time(),version=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        script=t.sha(t.Path(__file__).read_bytes()),args=sys.argv[1:],key=key,base=reference,bank=c['sha256'],results=rows)
    p=t.OUT/dest
    p.mkdir(exist_ok=False)
    t.put(p/'review.json',record)
if __name__=='__main__':main(*sys.argv[1:])
