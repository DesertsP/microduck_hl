"""Summarize completed scored rows. No calls to the simulator or controller.
Run on the selected version of index.csv. Local reads are optional in verify.
"""
import csv,json,gzip
from pathlib import Path
from collections import Counter
from .archive import HERE,create,sha
def summarize():
    idx=HERE/'index.csv'
    with idx.open('r',encoding='utf8',newline='') as f:entries=list(csv.DictReader(f))
    stages=Counter()
    count=Counter()
    full={}
    programs=set()
    total_explicit=expected=no_phys=0
    unknown=[]
    for r in entries:
        root=HERE/r['path']
        d=json.loads((root/'design.json').read_bytes())
        e=json.loads((root/'complete.json').read_bytes())
        mode=r['stage'];n=e['n']
        assert n==int(r['simulated'])
        if r['head_at_start']=='not logged':unknown.append(r['batch'])
        stages[mode]+=1;count[mode]+=n
        if mode in ('screen','pressure'):
            programs.add(d['source'])
            size=len(d['variants'])*int(r['cases_screened'])
            total_explicit+=len(d['variants']);expected+=size
            if d.get('full'):
                assert size==n
                full[r['batch']]=n
            else:
                assert size>=n
                no_phys+=size-n
    assert expected-no_phys==count['screen']+count['pressure']
    hx=json.loads((HERE/'evidence/hx.json').read_bytes())
    return dict(batches=len(entries),index_sha256_lf=sha(idx.read_bytes().replace(b'\r\n',b'\n')),
        stats_rows=sum(count.values()),batches_by_stage=dict(stages),rows_by_stage=dict(count),
        unknown_launch_commit=unknown,all_pairs_recomputed=full,screening_and_pressure_only=dict(
           candidate_case_pairs=expected,controller_programs=len(programs),variants_with_repetitions=total_explicit,
           not_resimulated=no_phys,resimulated=expected-no_phys),
        fitting_observations=dict(targets=json.loads((HERE/'evidence/targets.json').read_bytes())['n'],hx=hx['n']),
        separate_hx_replays=sum(r['count'] for r in hx['selections'].values()))
if __name__=='__main__':
    result=summarize()
    print(json.dumps(result,ensure_ascii=False,indent=1))
    if 'u76' in result['all_pairs_recomputed']:
        create(HERE/'evidence/ledger.json',(json.dumps(result,indent=1)+'\n').encode())

