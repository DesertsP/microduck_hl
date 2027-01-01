"""Check heterogeneity across instructions before selecting a single feedback law."""
from .campaign import *
def summarize(folder,tag):
    p=STORE/folder/tag
    meta=json.loads((p/'end.json').read_text())
    out=STORE/'counts'/('cross-'+folder+'-'+tag+'.json')
    if out.exists():
        saved=json.loads(out.read_text())
        if saved['hash']==meta['sha256']:return saved['summary']
    summary={}
    data=load(p)
    for actor in data[0][1]:
        name=tag if actor=='full_test' else actor[5:]
        v={}
        for t in TASKS[1:-1]:
            sel=[(c,r[actor]) for c,r in data if c[1]==t]
            clean={c[0]:r for c,r in sel if not c[-1]}
            z=[r for c,r in sel if c[-1]]
            v[t]=dict(falls=[sum(r['fall'] for c,r in sel if c[-1]==j) for j in LEVELS],
                n=len(z),dead=sum(r['fall'] for r in z),passed=sum(r['success'] for r in z),
                clean=len(clean),zero=sum(r['fall'] for r in clean.values()),held=sum(r['success'] for r in clean.values()),
                limit=sum('limit' in r['hard'] for r in z))
        summary[name]=v
    out.write_text(dump(dict(hash=meta['sha256'],summary=summary)))
    return summary
def compare(folders,tags):
    data={}
    for name in folders:
        for tag in ['control']+tags:
            if not (STORE/name/tag/'end.json').is_file():continue
            for actor,table in summarize(name,tag).items():
                for t,row in table.items():
                    # Only pool counts of common waveforms / identical conditions within each screen.
                    b=data.setdefault(t,{}).setdefault(actor,np.zeros(16,dtype=int))
                    b+=row['falls']+[row[k] for k in ['n','dead','passed','clean','zero','held','limit']]
    return data
def report(names,tags):
    data=compare(names,tags)
    for t,actors in data.items():
        print(t,'0.14/24/34  all  passed  zero  held  limit')
        for key,z in actors.items():print(key,*z[[0,1,2,10,11,13,14,15]].tolist())
if __name__=='__main__':report(sys.argv[1].split(','),sys.argv[2:])
