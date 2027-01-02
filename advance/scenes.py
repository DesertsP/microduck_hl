"""Read-only replays from archived cases. No trace is input to any controller."""
from .verify import records
from .gate import *
from .mission import entry,packet,HEALTH,VALID,FRESH,PATH,POSE,PLAN
from .totals import KEYS
from impulse import world
import base64, mujoco as mj
def encode(a):
    return base64.b64encode(np.ascontiguousarray(a).tobytes()).decode()
def meshes(m,grid=.0022):
    # Decimate render meshes by body. Collision simulation is not touched.
    groups=[];count=0
    for g in range(1,m.ngeom):
        if m.geom_group[g]!=2:continue
        i=m.geom_dataid[g]
        a,b=m.mesh_vertadr[i],m.mesh_faceadr[i]
        xyz=m.mesh_vert[a:a+m.mesh_vertnum[i]].astype(float)
        triangles=m.mesh_face[b:b+m.mesh_facenum[i]]
        rot=np.zeros(9)
        mj.mju_quat2Mat(rot,m.geom_quat[g])
        raw=xyz@rot.reshape(3,3).T+m.geom_pos[g]
        _,idx=np.unique(np.round(raw/grid).astype(int),axis=0,return_inverse=True)
        idx=idx.ravel()
        p=np.column_stack([np.bincount(idx,weights=x) for x in raw.T])/np.bincount(idx)[:,None]
        f=idx[triangles]
        f=f[(f[:,0]!=f[:,1])&(f[:,0]!=f[:,2])&(f[:,1]!=f[:,2])]
        _,ix=np.unique(np.sort(f,axis=1),axis=0,return_index=True)
        f=f[ix]
        if not len(f):continue
        color=m.mat_rgba[m.geom_matid[g],:3]
        assert p.shape[0]<65536
        groups.append([int(m.geom_bodyid[g])-1,color.round(3).tolist(),encode(np.rint(p*1e5).astype('<i2')),encode(f.astype('<u2'))])
        count+=len(f)
    print('display triangles',count,flush=True)
    return groups
def capture(src):
    mark='API int rollout('
    src=src.replace(mark,'''static double *capture_pose;
API void set_capture(double *p){capture_pose=p;}
'''+mark)
    key='    memcpy(o,d->qpos,7*sizeof(double));'
    assert src.count(key)==1
    return src.replace(key,'    if(capture_pose)memcpy(capture_pose+t*m->nq,d->qpos,m->nq*sizeof(double));\n'+key)
def build_world(src,service=False):
    if service:
        activate()
        old=recovery.engine_r
        recovery.engine_r=lambda:capture(stream_base())
        try:return recovery.Sequence(src)
        finally:recovery.engine_r=old
    world.engine=lambda:capture(engine())
    try:return Lab(True,True,False,src)
    finally:world.engine=engine
def replay(world,c,actor,r,kind=None,alternate=None):
    b=world.sims['full'];m=b.m
    hook=b.lib.set_capture;hook.argtypes=[ct.c_void_p];hook.restype=None
    n=1075 if kind else 350
    q=np.empty((n,m.nq),float)
    hook(q.ctypes.data)
    if alternate:
        inject,verdict=alternate
        y,z,log,s,x,*_=world.simulate(c,'test',length=n,extra=inject)
    elif not kind:y,z,*_=world.simulate(c,actor)
    else:_,(y,z,log,x)=entry(c,kind,'ok',actor,world)
    hook(None)
    assert sha(y.tobytes())==r['hash']
    assert np.array_equal(q[:,:7],y[:,:7])
    d=mj.MjData(m);pose=np.empty((len(y),15,7))
    for j in range(len(y)):
        d.qpos[:]=q[j];mj.mj_kinematics(m,d)
        pose[j,:,:3]=d.xpos[1:]
        pose[j,:,3:]=d.xquat[1:]
    pose[:,:,:3]*=10000
    pose[:,:,3:]*=30000
    assert abs(pose).max()<=32767
    tilt=angles(y)[0]
    fall=first(((z[:,:,9]<.07)|(z[:,:,10]<2**-.5)).any(1)|((y[:,15].astype(int)&2)!=0))
    curves=np.column_stack([tilt,np.linalg.norm(y[:,16:18],axis=1),
        z[:,:,0].max(1),z[:,:,2].max(1),support(y),np.max(abs(y[:,64:78]-y[:,78:92]),axis=1),
        log[:,1] if kind or alternate else np.zeros(len(y))])
    return dict(actor=actor,hash=r['hash'],fall=fall,passed=r.get('served' if kind else 'success',False),verdict=verdict if alternate else None,
            phase=r.get('phase'),up=r.get('up',-1),walk=r.get('walk',-1),
            rigid=encode(np.rint(pose).astype('<i2')),curves=curves.round(4).tolist())
def scenes(dry=False):
    folder=STORE/'dry' if dry else RESULT
    src=(STORE/'stage/i61/source.c').read_bytes().decode() if dry else locked()
    if dry:assert sha(src.encode())==json.loads((folder/'full0/design.json').read_bytes())['controller']
    picks={};seen=set();heads={}
    def take(name,condition):
        k=tuple(c)
        if condition and k not in seen and name not in picks:
            picks[name]=(c,r)
            seen.add(k)
    for j in range(1 if dry else 6):
        for c,r in records(folder/('full'+str(j))):
            a,b,t=[r['full_'+k] for k in KEYS]
            if c[0]==92000237 and c[5]=='hit':
                take('同机后退 · 无推也跌倒',not c[-1])
                take('同机后退 · 轻推后制动跌倒',c[-1]==.14)
                take('同机后退 · 较强短推反而免跌',c[-1]==.24)
            take('轻推右转 · 候选跌倒',c[0]==92000835 and c[5]=='hit' and c[-1]==.24)
            if not c[-1] or c[1] in ('stand','stop'):continue
            take('连续补步并恢复任务',a['fall'] and not b['fall'] and b['success'] and b['recovery']=='resumed' and len(b['transitions'])==3 and c[-1]>=.54 and t['fall'])
            take('候选救回 · RL 跌倒',b['success'] and t['fall'] and c[-1]>=.44)
            take('候选跌倒 · RL 站住',b['fall'] and not t['fall'] and not t['hard'])
            take('原主线站住 · 候选新增跌倒',not a['fall'] and b['fall'])
            take('免跌但未完整通过',not b['fall'] and not b['success'] and a['success'] and b['recovery']!='resumed')
            take('转弯中恢复',c[1].startswith('turn') and a['fall'] and b['success'] and b['recovery']=='resumed')
            take('后退中恢复',c[1]=='back' and a['fall'] and b['success'] and b['recovery']=='resumed')
            if a['fall'] and b['fall'] and t['fall']:
                for name,i,sign in [('头部峰值改善最大',0,-1),('头部峰值恶化最大',0,1),('躯干峰值恶化最大',2,1)]:
                    value=sign*(b['peaks'][i]-a['peaks'][i])
                    if name not in heads or heads[name][0]<value:heads[name]=(value,c,r)
    picks.update({k:(c,r) for k,(_,c,r) in heads.items()})
    w=build_world(src)
    items=[]
    for name,(c,r) in sorted(picks.items(),key=lambda item:0 if item[0].startswith('连续') else 1):
        items.append(dict(title=name,c=c,actors=[replay(w,c,k,r['full_'+k]) for k in KEYS]))
    if not dry:
        world2=build_world(src,True)
        done=set()
        for c,kind,condition,r in records(folder/'service/recover'):
            t=r['test']
            if not t['fall']:continue
            label='起身未成功' if t['up']<0 else '复跌' if t['relapse']>=0 else (
                    ('起身后执行手动新指令' if kind==1 else '起身后沿重规划弧线前进')
                    if t['served'] and abs(t['heading'])>.9 else None)
            if label and label not in done:
                done.add(label)
                items.append(dict(title=label,c=c,service=True,actors=[replay(world2,c,k,r[k],kind) for k in ['base','test']]))
        for c,t,bit,r in records(folder/'service/stop'):
            if r['fall'] or not r['after']:continue
            def event(x,*_):
                x[50:320,:3]=COMMANDS[c[1]]
                x[:,3]=HEALTH
                x[:,4]=VALID+1+FRESH+PATH+POSE+PLAN
                x[:,5]=42;x[:,6]=np.arange(len(x))+1
                x[c[3]+t,4]+=bit
            items.append(dict(title='停止后再次换脚',c=c,service=True,
                actors=[replay(world2,c,'test',r,None,(event,'未重放指令 · 再次换脚'))]))
            break
        for c,kind,on,z in records(folder/'service/again'):
            if not z['hold']['fall']:continue
            actors=[]
            for tag,fault in [('active','ok'),('hold','obstacle'),('cancel','cancel')]:
                def inject(x,*args):
                    packet(c,kind,fault)(x,*args)
                    alpha=(c[4]+2)%8*np.pi/4
                    x[on:on+5,7:10]=[2.4*np.cos(alpha),2.4*np.sin(alpha),0.]
                actors.append(replay(world2,c,tag,z[tag],kind,(inject,'复跌' if z[tag]['fall'] else '未复跌')))
            items.append(dict(title='起身后再受推 · 三种授权状态',c=c,second=on,service=True,actors=actors))
            break
    p=(STORE/'preview' if dry else DIR/'results')/'motion.json'
    p.write_text(dump(dict(mesh=meshes(w.sims['full'].m),items=items)),encoding='utf-8')
    print('verified',len(items),sum(len(x['actors']) for x in items),p.stat().st_size)
def render(dry=False):
    p=STORE/'preview' if dry else DIR/'results'
    (p.parent/'replay.html').write_text((DIR/'player.html.in').read_text(encoding='utf-8-sig').replace('__SCENES__',(p/'motion.json').read_text(encoding='utf-8')),encoding='utf-8')
if __name__=='__main__':
    dry=sys.argv[1]=='dry'
    if len(sys.argv)<3:scenes(dry)
    if (DIR/'player.html.in').is_file():render(dry)
