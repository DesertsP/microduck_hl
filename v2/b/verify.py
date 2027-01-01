"""Validate indexed route-B research records. Optional --local also reads the
larger local development simulation logs, never the separate final panels.
"""
from collections import Counter
from importlib import import_module
from pathlib import Path
import csv,gzip,hashlib,json,re,sys
from .policy import HERE
ROOT=HERE.parents[1]/"runs/v2/b"
def sha(x):return hashlib.sha256(x).hexdigest()
def verify(local=False):
    with (HERE/'index.csv').open(encoding='utf8',newline='') as f:
        rr=list(csv.DictReader(f))
    assert len(rr)==len({r['batch'] for r in rr})
    total=Counter()
    variants=0
    for r in rr:
        label=r['batch']; folder=HERE/r['path']
        d=json.loads((folder/'design.json').read_bytes())
        end=json.loads((folder/'complete.json').read_bytes())
        assert int(r['simulated'])==end['n'] and end['sha256']==r['stats_sha256'],label
        counts=json.loads(gzip.decompress((folder/'counts.json.gz').read_bytes()))
        assert counts['mode']==r['stage'],label
        assert sum(s['all']['n'] for s in counts['counts'].values())==end['n'],label
        total[r['stage']]+=end['n']
        if r['stage'] in ('screen','pressure'):
            h=d['source']
            assert sha(gzip.decompress((HERE/'evidence/programs'/(h[:16]+'.c.gz')).read_bytes()))==h==r['source_sha256'],label
            assert len(d['variants'])>0 and all(len(k)==12 for k in d['variants'].values()),label
            variants+=len(d['variants'])
        if r['stage']=='cases':
            assert sha(gzip.decompress((folder/'matched.jsonl.gz').read_bytes()))==end['sha256'],label
        if local:
            assert sha((ROOT/label/'stats.jsonl').read_bytes())==end['sha256'],label
            assert (ROOT/label/'design.json').read_text('utf8')==(folder/'design.json').read_text('utf8'),label
    from .windows import check as windows_check
    windows_check()
    for label in ('long1','patch2'):
        pack=HERE/'evidence'/label
        matched={x['actor']:x for x in map(json.loads,gzip.decompress((pack/'matched.jsonl.gz').read_bytes()).splitlines())}
        for part in json.loads((pack/'critical.json').read_bytes())['parts'].values():
            row=matched[part['actor']]
            assert part['case']==[row[k] for k in ('seed','task','kind','stress')]
            assert part['full_sha256']==row['trajectory']
            if part['start']==0 and part['end_exclusive']==part['n_total']:
                assert part['sha256']==part['full_sha256']
    for label in ['targets','hx']:
        data=(HERE/'evidence'/(label+'.json')).read_bytes()
        if local:assert json.loads((ROOT/label/'complete.json').read_bytes())==json.loads(data),label
    for f in (HERE/'evidence').glob('*-audit.json'):
        cfg=json.loads(f.read_bytes())
        assert sha((f.parent/(cfg['parent']+'.json')).read_bytes())==cfg['sha256'],f
    ledger=HERE/'evidence/ledger.json'
    if ledger.exists():
        from .ledger import summarize
        assert json.loads(ledger.read_bytes())==summarize()
    for x in HERE.glob('b[0-9][0-9].py'):
        api=import_module('.'+x.stem,__package__)
        assert sha(api.source().encode())==api.C_SHA256 and len(api.variants())==1,x
    for doc in ['README.md','AUDIT.md']:
        for link in re.findall(r'\]\(([^)]+)\)',(HERE/doc).read_text('utf8')):
            if not link.startswith(('http','#')):assert (HERE/link.partition('#')[0]).is_file(),link
    if local:
        labels={r['batch'] for r in rr}
        unlisted=[x.parent.name for x in ROOT.glob('*/complete.json') if x.parent.name not in labels and (x.parent/'stats.jsonl').is_file()]
        if unlisted:print('not yet indexed:',unlisted)
    print('complete batches',len(rr),'physical simulation rows',sum(total.values()),'per stage',dict(total),
          'parameter arrays including repetitions',variants)
if __name__=='__main__':verify('--local' in sys.argv)
