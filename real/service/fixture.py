"""Runs exclusively with the mock transport and a fresh private socket."""
from pathlib import Path
import time,socket,subprocess,sys,os,json,signal,tempfile,struct,shutil,hashlib
def check(x,msg):
 if not x:raise RuntimeError(msg)
def rpc(d,method,params=None):
 with socket.socket(socket.AF_UNIX) as s:
  s.settimeout(.7)
  s.connect(str(d/'bench.sock'))
  s.sendall((json.dumps(dict(jsonrpc='2.0',method=method,id=1,params=params or {}))+'\n').encode())
  return json.loads(s.makefile("rb").readline(500000))
def inspect(p):
 fds=[os.readlink(x) for x in Path(f"/proc/{p.pid}/fd").glob('*') if x.exists()]
 check(not any(x.startswith(('/dev/ttyS','/dev/i2c','/dev/serial')) or '.onnx' in x for x in fds),'unexpected hardware or model fd')
 check('libonnxruntime' not in Path(f'/proc/{p.pid}/maps').read_text().lower(),'active ORT')
def run(binary,folder,params,mode):
 old='/nonexistent/md-fixture'
 with tempfile.TemporaryDirectory(dir=folder,prefix="q-") as tmp:
  d=Path(tmp)
  for name in ['walk.mdwalk','constants.bin','deployment-contract.json']+[v.name for v in folder.glob('*.mdskill')]:
   (d/name).symlink_to(folder/name)
  cfg=params.replace(old,str(d))
  check('.onnx' not in cfg.lower() and str(d/'walk.mdwalk') in cfg,'profile')
  (d/'fixture.toml').write_text(cfg)
  env=dict(PATH='/usr/bin:/bin',HOME=str(d),LANG='C.UTF-8',MD_ZERO='fixture',ORT_DYLIB_PATH='/nonexistent/mdzero-disabled.so',RUST_LOG='warn',TOKIO_WORKER_THREADS='2')
  if mode=='inclined':(d/'fixture-inclined').touch()
  if mode in ('normal','inclined','arm_timeout'):(d/'fixture-arm-ms').write_text('95' if mode=='arm_timeout' else '33')
  cmd=[str(binary),'--params',str(d/'fixture.toml')]
  if mode=='normal':
   bad=subprocess.run(cmd,env=env,cwd=d,timeout=6,capture_output=True)
   check(bad.returncode!=0 and b"zero trial refused" in bad.stderr,"activation interlock")
   res=subprocess.run(cmd+['check-walk',str(d/'walk.mdwalk'),str(d/'constants.bin')],env=env,cwd=d,timeout=90,capture_output=True)
   check(res.returncode==0,res.stderr[-420:])
   checks=json.loads(res.stdout)
   check(checks['steps']==2975 and checks['resolved_toml'] and not checks['ort_loaded'],'native checks')
  else: checks=None
  with (d/'test.log').open('wb') as log:
   p=subprocess.Popen(cmd+['--fake','--socket',str(d/'bench.sock')],stdout=log,stderr=log,cwd=d,env=env,stdin=subprocess.DEVNULL)
   def status():
    return rpc(d,'robot.zeroStatus')['result']
   try:
    deadline=time.monotonic()+35
    while not (d/'bench.sock').exists() and time.monotonic()<deadline and p.poll() is None:time.sleep(.03)
    check(p.poll() is None and (d/'bench.sock').exists(),'mock boot')
    st=status()
    check(st['fixture'] and not st['armed'] and st['ort_absent'],'not isolated')
    inspect(p)
    routes=rpc(d,'robot.policies')['result']
    check('.onnx' not in json.dumps(routes).lower() and 'walk.mdwalk' in json.dumps(routes),'wrong policy list '+str(routes)[:160])
    denied=['robot.init','robot.do','robot.enable','robot.move','robot.loadPolicy','robot.setSkill','robot.busCommand','robot.shutdown','robot.setMode','robot.rebootMotors']
    for m in denied:check('unavailable on native service' in str(rpc(d,m,{'on':True})),m)
    while not status()['qualified'] and time.monotonic()<deadline:
     time.sleep(.04)
    check(status()['qualified'] and not status()['armed'],'no steady observation')
    inspect(p)
    steps=[]
    def move(x=0.,y=0.,r=0.):
     with socket.socket(socket.AF_UNIX) as s:
      s.settimeout(.5)
      s.connect(str(d/'bench.sock'))
      s.sendall((json.dumps(dict(jsonrpc='2.0',method='robot.move',params=dict(vx=x,vy=y,vyaw=r)))+'\n').encode())
    def press(first=False):
     res=rpc(d,'robot.init' if first else 'robot.enable',{} if first else dict(on=False,toggle=True))
     return res['result']['accepted']
    def pulse(sec,vector=(),gap=.095):
     until=time.monotonic()+sec
     while time.monotonic()<until:
      move(*vector)
      time.sleep(gap)
    def sample():
     with socket.socket(socket.AF_UNIX) as s:
      s.settimeout(.5)
      s.connect(str(d/'bench.sock'))
      s.sendall(b'{"jsonrpc":"2.0","id":1,"method":"robot.subscribe","params":{}}\n')
      f=s.makefile('rb')
      check('result' in json.loads(f.readline()),'subscribe')
      return json.loads(f.readline())['params']
    def step():
     st=status()
     steps.append((st['phase'],st['walk_frames'],st['input_frames'],st['home_ok']))
     return st
    check(not (d/'fixture-trial.sock').exists(),'legacy socket')
    (d/'fixture-pad').touch()
    def skill(name):
     return rpc(d,'robot.do',{'skill':name})
    names=['walk','sit_toggle','crouch','idle_chest','ground_pick','kick_left','kick_right','hop_stable','roulade']
    check(status()['actions']['names']==names,'route map')
    for bad in ['handstand','roller_stand','stand_test','invalid']:
     check('error' in skill(bad),'bad action '+bad)
    check(not skill('kick_left')['result']['accepted'],'started while limp')
    check(press(True),'init')
    time.sleep(.23)
    if mode=='handling':(d/'fixture-handling').touch()
    pulse(2.12)
    st=step()
    check(st['armed'] and st['phase']==1 and not st['walk_frames'],st)
    if mode=='handling':
     pulse(.4)
     (d/'fixture-handling').unlink()
     pulse(.22)
    if mode=='inclined':
     check(not st['home_ok'],st)
     press()
     pulse(.3)
     st=step()
     check(st['armed'] and not st['walk_frames'],st)
    else:
     check(step()['home_ok'],'entry not ready')
     check(press(),'enable')
     pulse(.28)
     st=step()
     check(st['armed'] and st['phase']==2 and st['walk_frames']>=9,st)
     pulse(.32,(.22,0.,0.),.02)
     v=sample()['move']
     check(v['requested'][0]>.19 and v['applied'][0]>.01,v)
     if mode in names[1:] or mode in ('cancel','padlost','drop_action','overlap','chain09'):
      for name in (names[1:] if mode=='chain09' else [mode if mode in names else 'crouch']):
       k=names.index(name)
       count=[0,350,325,350,290,175,175,210,200][k]
       pulse(.45)
       pre=status()['actions']['frames']
       resp=skill(name)
       check(resp.get('result',{}).get('accepted'),(name,resp))
       pulse(.26)
       a=status()['actions']
       check(a['current']==k and a['frames'][k]>pre[k],(name,'not running',a))
       if mode=='cancel':
        rpc(d,'robot.relax')
        pulse(.2)
        check(status()['confirmed_off'] and status()['actions']['current']==0,'cancel')
        break
       if mode=='padlost':
        (d/'fixture-pad').unlink()
        time.sleep(.88)
        x=status()['actions']
        check(x['revoked'] and x['current']==0,x)
        f=x['frames']
        (d/'fixture-pad').touch()
        pulse(.25)
        check(status()['actions']['frames'][k]==f[k],'unexpected auto resume')
        break
       if mode=='drop_action':
        (d/'fixture-drop').write_text('1')
       if mode=='overlap':
        skill('kick_right')
       if k==1:
        pulse(3.02)
        st=step()
        check(st['actions']['current']==1 and sample()['policy']=='sit',st)
        check(skill(name)['result']['accepted'],'rise')
       deadline=time.monotonic()+count*.02+2
       while time.monotonic()<deadline:
        pulse(.12)
        x=status()['actions']
        if x['current']==0:break
       pulse(.18)
       st=step(); x=st['actions']
       check(not x['failed'] and not x['revoked'] and x['current']==0 and sample()['policy']=='walk',(name,st))
       check(x['frames'][k]-pre[k]>=count if k==1 else x['frames'][k]-pre[k]==count,(name,x))
       check(all(x['frames'][i]==pre[i] for i in range(1,9) if i!=k),'cross-slot output')
     if mode.startswith('drop') and mode!='drop_action':
      count=int(mode[4:])
      (d/'temp').write_text(str(count))
      (d/'temp').rename(d/'fixture-drop')
      pulse(.42,(.16,0.,0.),.02)
      x=step()
      check(x['held_ticks']>=count and x['armed'] and x['phase']==2 and x['walk_frames']>st['walk_frames']+15,x)
      if count<=3:check(not (d/'fixture-illegal').exists(),'write during brief drop')
     if mode=='continuous':
      pulse(5.2,(.19,0.,0.),.02)
      check(sample()['move']['requested'][0]>.16,'fixed stop')
      pulse(7.1)
      x=step()
      check(x['armed'] and x['walk_frames']>=610 and x['phase']==2 and not x['walk_timer'],x)
     if mode=='stale':
      time.sleep(.92)
      x=step()
      v=sample()['move']
      check(x['armed'] and abs(v['applied'][0])<.01,(x,v))
     if mode=='normal':
      pulse(.28,(0.,-.12,0.),.02)
      check(sample()['move']['applied'][1]<-.01,'lateral')
      pulse(.28,(0.,0.,.64),.02)
      check(sample()['move']['applied'][2]>.02,'yaw')
      pulse(.45)
      check(press(),'disable')
      pulse(2.35)
      x=step()
      check(x['armed'] and x['phase']==1,x)
    rpc(d,'robot.relax')
    pulse(.4)
    stop=step()
    check(stop['confirmed_off'] and not stop['armed'] and stop['phase']==0,stop)
    inspect(p)
    if mode=='handling':
     check(press(True),'new operator request')
     pulse(.15)
     check(step()['armed'],'one shot lock')
     rpc(d,'robot.relax')
     pulse(.23)
     check(step()['confirmed_off'],'off')
    return dict(mode=mode,actions=stop["actions"],stages=steps,confirmed_off=True,ort_loaded=False,checks=checks,walk_frames=stop['walk_frames'],gaps=stop['held_ticks'],skipped=stop['native_no_write'])
   except BaseException:
    print((d/'test.log').read_text()[-1450:],file=sys.stderr)
    raise
   finally:
    if p.poll() is None:p.send_signal(signal.SIGTERM)
    try:p.wait(timeout=5)
    except subprocess.TimeoutExpired:p.kill();p.wait();raise
if __name__=='__main__':
 exe,base,cfg=map(lambda x:Path(x).resolve(),sys.argv[1:4])
 for m in sys.argv[4:]:
  print(json.dumps(run(exe,base,cfg.read_text(),m),separators=(',',':')),flush=True)
