"""Only development groups. Never load evidence from the holdout."""
from .totals import *
def shortlist():
    matrix=list(csv.DictReader((DIR/'development.csv').open(encoding='utf-8-sig')))
    groups=('stage','light','confirm')
    subset={'execution','base','i61','unity','soft'}|{'arc'+a for a in 'ABCDEF'}
    records=[]
    for a in sorted(subset):
        rows=[r for r in matrix if r['actor']==a and r['group'] in groups]
        if len(rows)!=3:continue
        assert {r['group'] for r in rows}==set(groups)
        assert len({r['controller'] for r in rows})==1
        totals=lambda k:sum(int(r[k]) for r in rows)
        record=dict(actor=a,n=totals('n'),falls=totals('fell'),passed=totals('passed'),zero=totals('fell0'),
                    limit=totals('limit'),complete=sum(int(r['positive'])==0 for r in rows))
        for level in LEVELS:
            record[f'fall{level:.2f}']=totals(f'fall{level:.2f}')
            record[f'n{level:.2f}']=totals(f'n{level:.2f}')
        records.append(record)
    rl=next(z for z in records if z['actor']=='execution')
    for z in records:
        gaps=[100*(z[f'fall{j:.2f}']-rl[f'fall{j:.2f}'])/z[f'n{j:.2f}'] for j in LEVELS]
        z.update(max_pp=round(max(0,*gaps),6),sum_pp=round(sum(max(n,0) for n in gaps),6),
                 met=sum(n<=0 for n in gaps))
    records.sort(key=lambda z:(z['max_pp'],z['sum_pp'],-z['complete'],z['zero'],-z['passed']))
    for z in records:print(z['actor'],z['met'],z['complete'],z['zero'],z['falls'],z['passed'],[z[f'fall{j:.2f}'] for j in LEVELS])
    writecsv(DIR/'shortlist.csv',records)
if __name__=='__main__':shortlist()
