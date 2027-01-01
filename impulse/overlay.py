"""Add labelled supplementary examples to the single-file viewer after review."""
from .statistics import *
from .finalsuite import restore
from .timeline import timelines
from .recovery import Sequence,entry

def update(name,extra):
    path=OUT/name
    src=restore()
    runs=timelines(name,src)
    lab=Sequence(src)
    report=json.loads((path/'summary.json').read_bytes())
    traces=json.loads((path/'traces/series.json').read_bytes())
    page=(HERE/'panel.html').read_text(encoding='utf-8-sig')
    section=(HERE/'timeline.html').read_text(encoding='utf-8-sig')
    handler=(HERE/'timeline.js').read_text(encoding='utf-8-sig')
    page=page.replace('</main>',section+'</main>').replace('</script>',handler+'</script>')
    info=json.loads((OUT/extra/'counterexample.json').read_bytes())
    assert sha((OUT/extra/'counterexample.npz').read_bytes())==info['sha256']
    curves={}
    with np.load(OUT/extra/'counterexample.npz',allow_pickle=False) as data:
        for actor in ['base','test','execution']:
            y,z=data[actor],data[actor+'_contact']
            assert sha(y.tobytes())==info[actor]['hash']
            curves[actor]=np.c_[angles(y)[0],np.linalg.norm(y[:,16:18],axis=1),z[:,:,0].max(1),z[:,:,2].max(1),support(y)].round(3).tolist()
    traces={'补测 · 侧推新增跌倒':dict(case=info['case'],curves=curves),**traces}
    examples={8352849:'补测 · 后退复跌',8352946:'补测 · 停止后复跌',8354995:'补测 · 倒地待命'}
    for c,k,f,r in read(extra+'_task'):
        if c[0] not in examples:continue
        v=dict(case=c,kind=k,frame=max(r['test']['relapse'],r['test']['down']))
        for actor in ['base','test']:
            q,(y,z,log,x)=entry(c,k,f,actor,lab)
            assert q==r[actor]
            jumps=np.r_[0.,np.abs(np.diff(y[:,78:92],axis=0)).max(axis=1)]
            v[actor]=dict(info=q,values=np.c_[angles(y)[0].round(1),jumps.round(4),
                 log[:,:2].astype(int),((y[:,15].astype(int)&16)>0),y[:,:2].round(3)].tolist())
        runs[examples[c[0]]]=v
    assert all(k in runs for k in examples.values())
    def summary(n):
        return json.loads((OUT/n/'summary.json').read_bytes())
    b=summary(name+'_task');a=b['all']['test'];f=b['checks'];e=summary(extra+'_task')['all']['test']
    main=f"正式组 {a['n']} 条中首次跌倒 {a['fall']} 次，站稳 {a['rose']} 次。{a['resumed']} 条进入续行，其中 {a['good']} 条完整通过，复跌 {a['relapse']} 次。{f['n']} 条联锁逻辑均符合预期，运动时注入异常后有 {sum(f['falls'].values())} 条跌倒。"
    contrast=summary(extra)['extra']['contrasts']['full_base__full_test']
    impact=json.loads((path/'loading.json').read_bytes())['common']
    base,test=[impact['actors'][k] for k in ['full_base','full_test']]
    notice=f"""<section><h2>需要复核的风险</h2>
<p><b>头部先触地增加</b>　正式受扰组双方都倒的 {impact['n']:,} 条中，头部最先或并列最先触地 {base['first']} → {test['first']} 次。首触后 100 ms 头部冲量中位数 {base['impulse'][0][0]:.3f} → {test['impulse'][0][0]:.3f} N·s。</p>
<p><b>补测有新增跌倒</b>　全身模型额外 {contrast['n']:,} 条中新增 {contrast['new']} 次。左移受推 1.20 N·s 的反例见下方关键轨迹。</p>
<p><b>补测有续行后复跌</b>　另 {e['n']:,} 条连续任务中进入续行 {e['resumed']:,} 次，复跌 {e['relapse']} 次，其中 {e['after_stop']} 次在停止后。最大单帧目标变化 {e['peak_jump']:.3f} rad。下方可逐帧检查。</p>
<small>以上数据固定，不随筛选改变。补测在揭盲后完成，独立于原验收分母。</small></section>"""
    page=page.replace('</header>','</header>'+notice)
    page=page.replace('__REPORT__',dump(report)).replace('__SERVICE__',dump(main)).replace('__TRACES__',dump(traces))
    page=page.replace('__TIMELINES__',dump(runs))
    (path/'review.html').write_text(page,encoding='utf-8')
if __name__=='__main__':update(*sys.argv[1:])
