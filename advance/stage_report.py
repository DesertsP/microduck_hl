from .campaign import *
def report():
    folder=STORE/'stage'
    paths=[p for p in folder.iterdir() if p.name!='control' and (p/'config.json').is_file()]
    cases=stage_cases()
    def brief(tag,actors):
        path=folder/tag
        rows=load(path)
        assert all(tuple(c)==a for (c,r),a in zip(rows,cases,strict=True))
        out=[]
        for actor in actors:
            a=[(c,r['full_'+actor]) for c,r in rows if c[1] in TASKS[1:-1]]
            f=[sum(r['fall'] for c,r in a if c[-1]==level) for level in [0.]+LEVELS]
            pushed=[r for c,r in a if c[-1]]
            clean=[r for c,r in a if not c[-1] and c[5]=='hit']
            risk=[r for c,r in rows if c[1]=='stop' and c[-1]]
            stand=[r for c,r in rows if c[1]=='stand' and c[-1]]
            summary=dict(tag=actor if tag=='control' else tag,clean=f[0]//3,counts=f[1:],fall=sum(f[1:]),
              success=sum(r['success'] for r in pushed),held=sum(r['success'] for r in clean),
              stop=sum(r['full_'+actor]['fall'] for r in risk),stand=sum(r['full_'+actor]['fall'] for r in stand),
              hard=sum(bool(r['hard']) for r in pushed),limit=sum('limit' in r['hard'] for r in pushed),
              peak=np.percentile([r['peaks'] for r in pushed],95,axis=0).round(2).tolist(),
              headfirst=sum(r['impact']==r['first_head']>=0 for r in pushed))
            out.append(summary)
        return out
    cache=STORE/'stage.json'
    data=json.loads(cache.read_text()) if cache.is_file() else brief('control',['execution','base'])
    for p in paths:
        if p.name not in [r['tag'] for r in data]:data+=brief(p.name,['test'])
    cache.write_text(dump(data))
    for item in data:
        d=np.array(item['counts'])-np.array(data[0]['counts'])
        print(item['tag'],int((d<=0).sum()),item['clean'],item['counts'],item['fall'],item['success'],item['limit'],item['peak'])
if __name__=='__main__':report()
