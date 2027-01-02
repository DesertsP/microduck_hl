"""Verify the selected, already-revealed diagnostic against the registered results."""
from .statistics import *
def verify(name):
    src=ROOT.parent/'microduck_rl_review_0101/neck355'
    def table(k):
        with (src/(k+'.csv')).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
    rows={tuple(c):r for c,r in combined(name)}
    with gzip.open(OUT/name/'loading.jsonl.gz') as f:
        contact={tuple(c):v for c,v in map(json.loads,f)}
    eligible={c for c,v in contact.items() if rows[c]['full_test']['fall'] and rows[c]['full_base']['fall']
              and not rows[c]['full_execution']['fall'] and v['full_test']['head_first'] and not v['full_base']['head_first']}
    seen=set()
    totals=Counter()
    leads=[]
    for item in table('index'):
        c=(int(item['seed']),item['task'],item['floor'],int(item['push']),int(item['axis']),item['wave'],float(item['Ns']))
        assert c in eligible and c not in seen
        seen.add(c)
        r=rows[c]
        p=src/item['file']
        assert sha(p.read_bytes())==item['sha256']
        with np.load(p,allow_pickle=False) as a:
            for alias,k in [('parent','full_base'),('original','full_test'),('rl','full_execution')]:
                assert sha(a[alias].tobytes())==r[k]['hash'],(c,alias)
                totals['matched']+=1
        gate=int(item['gate'])
        assert int(item['fall5'])==r['full_test']['at5']
        leads.append(5*int(item['fall5'])-20*gate)
        z=r['full_execution']
        totals.update(clean=not z['hard'],strict=z['success'],early=gate<c[3],before=r['full_test']['at5']<c[3]*4)
    assert eligible==seen
    out=dict(n=len(seen),machines=len({c[0] for c in seen}),counts=totals,lead_ms=quant(leads),
        external={f:sha((src/f).read_bytes()) for f in ('index.csv','ablation.csv','nominal.csv')},
        external_summary={k:[z for z in table(k) if z['group'] in ('all','nominal')] for k in ['ablation','nominal']})
    print(len(seen),totals,out['lead_ms'])
    (OUT/name/'neck_review.json').write_text(dump(out))
if __name__=='__main__':verify(sys.argv[1])
