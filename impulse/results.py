"""Derive the task funnel, vetoes, sentinels and an offline viewer directly from the locked data."""
from .statistics import *
from .finalsuite import restore,metadata,FROZEN
from .contracts import contracts
from .traces import save
def recovery_summary(name,with_faults=True):
    rows=read(name+'_task')
    def summarize(records):
        data={}
        for who in ['base','test']:
            a=[(c,k,r[who]) for c,k,f,r in records]
            delays=lambda j,h:quant([(z[j]-z[h])*.02 for c,k,z in a if z[j]>=0 and z[h]>=0])
            data[who]=dict(n=len(a),fall=sum(z['fall'] for c,k,z in a),fallen=sum(z['down']>=0 for c,k,z in a),
             started=sum(z['begin']>=0 for c,k,z in a),rose=sum(z['up']>=0 for c,k,z in a),
             eligible=sum(z['up']>=0 and c[1] not in ('stand','stop') for c,k,z in a),
             resumed=sum(z['walk']>=0 for c,k,z in a),moved=sum(z['walk']>=0 and z['steps']>0 for c,k,z in a),
             good=sum(meets(c,k,z) for c,k,z in a),relapse=sum(z['relapse']>=0 for c,k,z in a),
             after_walk=sum(z['walk']>=0 and z['relapse']>=0 for c,k,z in a),
             after_stop=sum(z['halt']>=0 and z['relapse']>=0 for c,k,z in a),
             holds=sum(z['up']>=0 and c[1] in ('stand','stop') and z['walk']<0 for c,k,z in a),
             fault=Counter(str(z['reason']) for c,k,z in a if z['failure']>=0),
             head_change=quant([abs(z['heading'])*180/np.pi for c,k,z in a if z['walk']>=0]),
             peak_jump=max(z['jump'] for c,k,z in a),limit=sum(z['limit']>0 for c,k,z in a),
             down_to_start=delays('begin','down'),grant_to_start=delays('begin','grant'),start_to_up=delays('up','begin'),
             up_to_go=delays('walk','up'),down_to_go=delays('walk','down'))
        data['new_fall']=sum(not r['base']['fall'] and r['test']['fall'] for c,k,f,r in records)
        data['lost_recovery']=sum(r['base']['up']>=0 and r['test']['fall'] and r['test']['up']<0 for c,k,f,r in records)
        data['gained_recovery']=sum(r['base']['fall'] and r['base']['up']<0 and r['test']['up']>=0 for c,k,f,r in records)
        return data
    summary=dict(all=summarize(rows),manual=summarize([r for r in rows if r[1]==1]),
        auto=summarize([r for r in rows if r[1]==2]))
    for task in TASKS:summary[task]=summarize([r for r in rows if r[0][1]==task])
    if not with_faults:
        (OUT/(name+'_task')/'summary.json').write_text(dump(summary))
        return summary
    checks=json.loads((OUT/(name+'_fault')/'result.json').read_bytes())
    summary['checks']=dict(n=len(checks),passed=sum(z['passed'] for c,z in checks),
        falls=Counter(c[4] for c,z in checks if c[2]=='moving' and z['fall_after']),
        active=sum(c[2]=='moving' for c,z in checks))
    (OUT/(name+'_task')/'summary.json').write_text(dump(summary))
    return summary
def verify_run(name,src):
    meta=metadata(src)
    for suffix in ['','_task','_rl','_q09','_fault','_reg']:
        folder=OUT/(name+suffix)
        cfg=json.loads((folder/'design.json').read_bytes())
        if suffix=='':assert cfg['source']==meta['controller'] and cfg['engine']==meta['engine'] and sha(dump(cfg['cases']).encode())==meta['main']
        elif suffix=='_task':assert cfg['source']==meta['mock'] and sha(dump(cfg['jobs']).encode())==meta['continuation']
        elif suffix=='_reg':assert cfg['src']==meta['controller']
        elif suffix=='_fault':assert cfg['source']==meta['mock']
        else:assert cfg['engine']==meta['engine']
        if suffix!='_fault':assert sha((folder/'pairs.jsonl.gz').read_bytes())==json.loads((folder/'end.json').read_bytes())['sha256']
    return contracts(src)
def viewer(name):
    path=OUT/name
    report=json.loads((path/'summary.json').read_bytes())
    rec=recovery_summary(name)
    r=rec['all']['test'];j=rec['checks']
    line=f"{r['n']} 条连续任务中，候选跌倒 {r['fall']} 次，开始起身 {r['started']} 次，稳定站起 {r['rose']} 次。{r['eligible']} 条有续行需求，{r['resumed']} 条进入续行，{r['good']} 条达到运动与停稳判据。站起后复跌 {r['relapse']} 次。另测 {j['n']} 条联锁，符合预期 {j['passed']} 条，运动时注入异常后有 {sum(j['falls'].values())} 条跌倒。"
    page=(HERE/'panel.html').read_text(encoding='utf-8-sig')
    from .timeline import timelines
    section=(HERE/'timeline.html').read_text(encoding='utf-8-sig')
    handler=(HERE/'timeline.js').read_text(encoding='utf-8-sig')
    page=page.replace('</main>',section+'</main>').replace('</script>',handler+'</script>')
    page=page.replace('__TIMELINES__',dump(timelines(name,restore())))
    page=page.replace('__REPORT__',dump(report)).replace('__SERVICE__',dump(line)).replace('__TRACES__',(path/'traces/series.json').read_text())
    (path/'review.html').write_text(page,encoding='utf-8')
    print(line)
if __name__=='__main__':
    name=sys.argv[1]
    src=restore()
    print(verify_run(name,src))
    output(name)
    save(name,src)
    viewer(name)
