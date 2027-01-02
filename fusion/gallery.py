"""Small deterministic gallery of blind successes and failures. Re-run hashes must match."""
from .blind import *
from advance import longview as view
import tempfile
def adapt(bank,path):
    with tempfile.TemporaryDirectory() as d:
        tmp=Path(d)
        for filename in ['player.html.in','longview.js']:
            shutil.copyfile(Path('advance')/filename,tmp/filename)
        with patch.object(view,'DIR',tmp):view.render(bank)
        html=(tmp/'journey.html').read_text(encoding='utf8')
    html=html.replace("base:'原主线',test:'纯 C 候选'","base:'soft',test:'Fusion 纯 C'")
    html=html.replace("if(base&&r.detected>=0)return '原主线缺少起身后的续行服务。';","")
    html=html.replace("sel.value=last in item.choices?last:'live1' in item.choices?'live1':'live2';","sel.value=last in item.choices?last:Object.keys(item.choices)[0];")
    html=html.replace("live:'持续指令',","live:'持续指令',halt:'5 秒零速',")
    html=html.replace("if(k!=='execution'&&v[6]===1)","if(k==='test'&&v[7]===2)return '连续起身启动';if(k!=='execution'&&v[6]===1)")
    html=html.replace("if(!r)return s+mark", """if(r){
        s+='<p>全生命周期任务 <b>'+(r.north==null?'单列':r.north?'成功':'失败')+'</b> · 头部 '+r.head_ns.toFixed(2)+' N·s</p>';
        if(!scene.cut)s+='<p>全程进度 '+Math.round(r.gain*100)+'% · 末 4 秒 '+Math.round(r.last_gain*100)+'%</p>';
    }
    if(!r)return s+mark""")
    html=html.replace('授权续行','任务输出').replace('服务确认','内部回正').replace('续行达标','1 秒进展')
    html=html.replace('<a href="replay.html">原回放</a>　<a href="dashboard.html">九档对比</a>','<a href="REPORT.md">查看全部结果</a>')
    html=html.replace('原 7 秒只跑步行入口，5 秒发出零速。延长组使用启发式起身服务，RL 保持原生闭环。','soft 与 Fusion 接入外部许可，RL 使用原生闭环。')
    html=html.replace('任务续行要求再验证 1 秒实际运动。','1 秒进展是中间事件。持续任务还要求全程与末 4 秒进度达标、最终稳定且无复跌。')
    path.write_text(html,encoding='utf8')
def choose(rows):
    rules=[
        ('同跌 · 更早站起',lambda a,c,r,t: t=='live' and a['stable']>c['stable']+60 and c['continued'] and r['fall']>=0),
        ('避免复跌',lambda a,c,r,t:t=='live' and a['relapse']>=0 and c['continued']),
        ('仍有复跌',lambda a,c,r,t:t=='live' and c['relapse']>=0),
        ('回正未完成任务',lambda a,c,r,t:t=='live' and c['stable']>=0 and not c['north'] and r['north']),
        ('未能回正',lambda a,c,r,t:t=='live' and c['fall']>=0 and c['stable']<0),
        ('RL 更快',lambda a,c,r,t:t=='live' and r['stable']>=0 and c['stable']>r['stable']+70),
        ('二次受推',lambda a,c,r,t:t=='again' and c['fall']>=0 and c['north']),
        ('撤销后平衡',lambda a,c,r,t:t=='cancel' and c['stable']>=0 and c['north'])]
    seen=set()
    for title,match in rules:
        for (_,job),g in rows:
            if job[0][0] not in seen and match(g[0],g[1],g[3],job[2]):
                seen.add(job[0][0])
                yield title,job,g
                break
def render(rows,k,path):
    start_score()
    bank=dict(mesh=json.loads(Path('advance/results/motion.json').read_bytes())['mesh'],items=[],selected=0)
    for title,job,expected in choose(rows):
        c,kind,tag=job
        actors=[]
        for kn,actor,idx,name in [(SOFT,'test',0,'base'),(k,'test',1,'test'),(SOFT,'execution',3,'execution')]:
            setp(kn)
            z=view.branch(job,actor)
            assert z['r']['hash']==expected[idx]['hash']
            z['actor']=name
            z['r']=expected[idx]
            actors.append(z)
        scene=dict(actors=actors,c=c,long=True,kind=kind,tag=tag,second=800 if tag=='again' else None,cut=tag in ('halt','cancel'))
        bank['items'].append(dict(title=title+' · '+str(c[0]),c=c,choices={tag+str(kind):view.pack(scene)}))
    assert bank['items']
    adapt(bank,path)
    print(len(bank['items']),path.stat().st_size)
if __name__=='__main__':
    render(list(read(archive,'long0'))+list(read(archive,'long1')),verify(),root/'replay.html')
