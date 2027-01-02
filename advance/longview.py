"""Generate a self-contained switchable viewer from re-simulated rigid-body poses."""
from . import journey as j
from .journey import *
from .journey_stats import matched
import base64
import mujoco as mj
from io import BytesIO

def compact(q,world):
    model=world.sims['full'].m
    d=mj.MjData(model)
    pose=np.empty((N,15,7))
    for i,row in enumerate(q):
        d.qpos[:]=row
        mj.mj_kinematics(model,d)
        pose[i,:,:3]=d.xpos[1:]
        pose[i,:,3:]=d.xquat[1:]
    pose[:,:,:3]*=4000
    pose[:,:,3:]*=30000
    assert abs(pose).max()<32767
    x=np.rint(pose).astype('<i2')
    x[1:]=x[1:]-x[:-1]
    return scenes.encode(x)
def branch(job,actor,expected=None,original=None):
    r,y,z,log,q,cmd=j.trial(job,actor,True)
    if expected is not None:assert expected==r
    if original is not None:
        # Compare all numeric columns through the last frame before first disturbance.
        assert np.array_equal(y[:job[0][3]],original[:job[0][3]])
        r['identical']=first(np.any(y[:350]!=original,axis=1))
    tilt,yaw=angles(y)
    curves=np.column_stack([tilt,np.linalg.norm(y[:,16:18],axis=1),
        z[:,:,0].max(1),z[:,:,2].max(1),support(y),np.max(abs(y[:,64:78]-y[:,78:92]),axis=1),
        log[:,1],log[:,0],log[:,3]>.001])
    return dict(actor=actor,fall=r['fall'],r=r,rigid=compact(q,j.lab),curves=curves.round(4).tolist())
def pack(obj):
    return base64.b64encode(gzip.compress(dump(obj).encode(),compresslevel=4,mtime=0)).decode()

def render(bank):
    text=(DIR/'player.html.in').read_text(encoding='utf-8-sig')
    def replace(a,b):
        nonlocal text
        assert a in text,a
        text=text.replace(a,b)
    def section(a,b,new):
        nonlocal text
        i=text.index(a);end=text.index(b,i)
        text=text[:i]+new+text[end:]
    replace('同一扰动下，谁能站稳？','跌倒之后，谁能继续原任务？')
    replace('同机轨迹回放','三方全程回放')
    replace('同步回放','跌倒、起身与续行')
    replace('<select id="scene"></select>', '<select id="scene"></select><select id="variant" aria-label="控制入口与指令"></select>')
    replace('<a href="dashboard.html">看完整对比</a>', '<a href="replay.html">原回放</a>　<a href="dashboard.html">九档对比</a>')
    replace('<div class="note">','<div class="box" id="events"></div><div class="note">')
    section('普通场景为三方独立闭环。','</div>\n</main>', '原 7 秒只跑步行入口，5 秒发出零速。延长组使用启发式起身服务，RL 保持原生闭环。物理站起要求连续 0.5 秒满足高度、倾角、角速与承重条件。任务续行要求再验证 1 秒实际运动。累计冲量含持续压地。时间精度为 20 ms。')
    replace('</style>',"""#events{display:grid;grid-template-columns:repeat(3,minmax(0,1fr))}
#events p{margin:5px 0;font-size:13px}#events button{border:none;background:#eff3f5;font-size:13px;padding:5px 7px;margin:2px 3px 2px 0}
#events button:hover{background:#e0efed}#events button b{font-weight:500;color:#006d59}
#variant{max-width:100%;color:#075c50}#scene{max-width:min(100%,360px)}#meta{line-height:1.7}
@media(max-width:690px){#events{display:block}#events .item{padding:10px 12px}#view{height:185px}}
</style>""")
    replace('/1e4','/(scene.long?4e3:1e4)')
    replace('if(scene.service)status=', 'if(scene.long)status=statusAt(a,v);else if(scene.service)status=')
    replace('function paint(){',"""function paint(){if(!scene)return;""")
    replace("const ms=(frame-(scene.second||scene.c[3]))*20;", "const ms=(frame-scene.c[3])*20;")
    replace("scene.second?'相对追推 ':scene.c[6]?", "scene.c[6]?")
    replace("if(scene.second){g.fillStyle=", """if(scene.cut){g.fillStyle='#a9511c';g.fillRect(X(250),6,1,h-23);g.fillText('撤速',X(250)+3,16)}
 if(scene.second){g.fillStyle=""")
    section('function change(){',"el('scene').onchange=change;",(DIR/'longview.js').read_text(encoding='utf-8-sig')+'\n')
    replace("el('push').onclick=()=>go(scene.second||scene.c[3])","el('push').onclick=()=>go(scene.c[3])")
    replace('__SCENES__',dump(bank))
    (DIR/'journey.html').write_bytes(text.encode('utf8'))

def make(preview=False):
    src=locked()
    old=json.loads((DIR/'results/motion.json').read_bytes())
    j.setup_world(src)
    ref=Lab(True,True,False,src)
    bank=dict(mesh=old['mesh'],items=[])
    index=[]
    def add(title,c,variants,orig=None):
        item=dict(title=title,c=c,choices={})
        values={}
        if orig:
            for a in orig['actors']:
                k=a['actor']
                y=ref.simulate(c,k)[0]
                assert sha(y.tobytes())==a['hash']
                values[k]=y
            item['choices']['old']=pack(orig)
        info={}
        for kind,tag,expected in variants:
            job=(c,kind,tag)
            key=tag+str(kind)
            actors=[branch(job,k,expected[i] if expected else None,values.get(k)) for i,k in enumerate(KEYS)]
            for x in actors:index.append(dict(scene=title,scenario=key,actor=x['actor'],**x['r']))
            info[key]=[a['r'] for a in actors]
            item['choices'][key]=pack(dict(actors=actors,c=c,long=True,kind=kind,tag=tag,
                second=SECOND if tag=='again' else None,cut=tag in ('stop','cancel','blocked','fault')))
        for key,values in info.items():
            live=info.get('live'+key[-1])
            if live:
                field='prefix16' if key.startswith('again') else 'pre' if key.startswith('denied') else 'prefix5'
                assert all(x[field]==y[field] for x,y in zip(values,live,strict=True))
        bank['items'].append(item)
        print(title,len(index),flush=True)
    for i in ([11] if preview else range(14)):
        oldrow=old['items'][i]
        variants=[(k,t,None) for k in (1,2) for t in ('live','stop','again')]
        add('原 '+str(i+1)+' · '+oldrow['title'],tuple(oldrow['c']),variants,oldrow)
    if not preview:
        data=matched(OUT_J/'trials',list(j.schedule()))
        groups=defaultdict(list)
        for (c,k,tag),g in data:
            if c[-1]==.84:groups[tuple(c)].append((k,tag,g))
        selected=set()
        for label,match in [
            ('共同跌倒 · 手动新指令',lambda k,a,b,r,v:k==1 and min(a['fall'],b['fall'],r['fall'])>=0 and b['ready']>=0 and b['served']>=0 and r['served']>=0 and r['deep_before']),
            ('共同跌倒 · 自主重规划',lambda k,a,b,r,v:k==2 and min(a['fall'],b['fall'],r['fall'])>=0 and b['served']>=0 and b['heading']>.6),
            ('起身权限与故障',lambda k,a,b,r,v:len(v)==7 and b['ready']>=0 and b['served']>=0),
            ('RL 站起 · 候选未站起',lambda k,a,b,r,v:b['fall']>=0 and b['stable']<0 and r['stable']>=0),
            ('候选站起 · RL 未站起',lambda k,a,b,r,v:r['fall']>=0 and r['stable']<0 and b['stable']>=0),
            ('复跌 · 再次受扰',lambda k,a,b,r,v:any(x['at_second'] and x['after_second']>=0 for x in v[1][2]))]:
            for c,v in groups.items():
                k,tag,g=v[0]
                assert tag=='live' and v[1][1]=='again'
                if c not in selected and match(k,*g,v):
                    selected.add(c);add(label,c,v);break
    bank['selected']=next((i for i,a in enumerate(bank['items']) if a['title'].startswith('共同跌倒')),0 if preview else 11)
    if preview:
        path=STORE/'pilot-gallery.json'
        path.write_text(dump(bank),encoding='utf8')
    else:writecsv(OUT_J/'gallery.csv',index)
    render(bank)
    print('size',(DIR/'journey.html').stat().st_size)
if __name__=='__main__':
    if len(sys.argv)==1:make()
    elif sys.argv[1]=='render':render(json.loads((STORE/'pilot-gallery.json').read_bytes()))
    else:make(True)
