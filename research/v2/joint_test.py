"""Check motion and post-turn activations compose without shared-state corruption.
Only selected development cases. Re-run merged controller against the original
per-row hashes of isolated policies from gate15 and n30. Not an acceptance run.
"""
from . import assemble,trial as t,check
from pathlib import Path
import json,sys,time

def main(name):
    path=t.OUT/name
    path.mkdir(exist_ok=False)
    prior=t.ROOT/'v2/evidence/gate15'
    src=assemble.with_b30((prior/'source.c').read_text('utf8'))
    k=json.loads((prior/'design.json').read_bytes())['variants']['r07']
    t.initialize(src,{"combined":k},None,False)
    examples=[]
    start=time.time()
    for q,actor in [('gate15','r07'),('b/n30','t0.69_0.44')]:
        rows=[]
        with (t.OUT/q/'stats.jsonl').open('rb') as f:
            for r in map(json.loads,f):
                if r['actor']!=actor or not r['trigger']:continue
                key=tuple(r[n] for n in check.KEY)
                if q=='gate15' and key[1].startswith('turn'):continue
                if not 9641000<=key[0]<=9641511:raise ValueError("not development")
                merged=t.work(key)[0]
                rows.append(dict(key=key,actor=actor,parent=r['trajectory'],result=merged['trajectory'],
                                 parent_first=r['first_trigger'],merged_first=merged['first_trigger']))
                if len(rows)==16:break
        print(q,len(rows),sum(v['result']==v['parent'] for v in rows),flush=True)
        examples.extend(rows)
    t.put(path/'audit.json',dict(base='gate15/r07',post='b30',source=t.sha(src.encode()),
                               elapsed=time.time()-start,examples=examples))
    if len(examples)<32 or any(v['result']!=v['parent'] or v['merged_first']!=v['parent_first'] for v in examples):
        raise SystemExit('not equivalent')
if __name__=='__main__':main(sys.argv[1])
