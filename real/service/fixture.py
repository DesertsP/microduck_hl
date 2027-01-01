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
    for m in denied:check('locked pad-only' in str(rpc(d,m,{'on':True})),m)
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
    check(not press(True),'no heartbeat')
    pulse(.09,(.25,0.,0.),.018)
    check(not press(True),'stick held at entry')
    pulse(.25)
    check(press(True),'init')
    time.sleep(.03)
    check(not press(),'early arm')
    if mode!='arm_timeout':
     if mode=='placing':
      pulse(.36)
      (d/'fixture-handling').touch()
      pulse(.21)
      check(status()['armed'] and not status()['home_ok'] and status()['home_pauses']>=6,'HOME motion pause')
      (d/'fixture-handling').unlink()
     pulse(2.36)
     st=step()
     check(st['phase']==1 and st['armed'] and not st['walk_frames'],st)
     if mode=='inclined':
      check(not st['home_ok'] and not press(),'tilted')
      rpc(d,'robot.relax')
     else:
      check(st['home_ok'],st)
      if mode=='normal':
       pulse(.10,(.15,0.,0.),.02)
       check(not press(),'stick held at walk entry')
       pulse(.24)
      if mode=='placing':
       (d/'fixture-handling').touch()
       pulse(.28)
       check(not press() and status()['armed'] and status()['phase']==1 and not status()['home_ok'],'unstable handoff')
       (d/'fixture-handling').unlink()
       pulse(.25)
       check(status()['home_ok'] and not (d/'fixture-illegal').exists(),status())
      check(press(),'walk')
      pulse(.31)
      st=step()
      check(st['phase']==2 and st['walk_frames']>=10 and not st['input_frames'],st)
      pulse(.36,(.32,0.,0.),.018)
      v=sample()['move']
      check(.01<v['applied'][0]<=.120001 and .1199<=v['requested'][0]<=.120001,v)
      st=step()
      check(st['input_frames']>=12 and st['armed'],st)
      if mode=='normal':
       for vec,axis,sign in [((0,-.2,0),1,-1),((0,0,.8),2,1),((-.22,0.,0),0,-1)]:
        pulse(.32,vec,.018)
        v=sample()['move']
        check(sign*v['applied'][axis]>.001 and abs(v['requested'][axis])<=[.060001,.060001,.400001][axis],v)
       pulse(.55)
       v=sample()['move']
       check(v['requested']==[0,0,0] and max(map(abs,v['applied']))<.01,v)
       step()
       rpc(d,'robot.relax')
      elif mode=='placing':rpc(d,'robot.relax')
      elif mode=='rate_walk':
       (d/'fixture-handling').touch()
       pulse(.11, (.06,0.,0.),.018)
       check(status()['confirmed_off'] and status()['aborted'] and status()['guard_mask']&2 and not (d/'fixture-illegal').exists(),status())
      elif mode=='estop':rpc(d,'robot.stop')
      elif mode=='toggle':check(press(),'third press did not stop')
      elif mode=='stale':pass
      elif mode=='idle_loss':
       pulse(.2)
       time.sleep(.24)
      elif mode in ('drop1','drop3','drop4','imu'):
       n=int(mode[-1]) if mode!='imu' else 1
       if mode=='imu':(d/'fixture-imu').touch()
       (d/'count.tmp').write_text(str(n))
       (d/'count.tmp').rename(d/'fixture-drop')
       pulse(.28,(.06,0.,0.),.018)
       rc=step()
       check(not (d/'fixture-illegal').exists(),'write on missing frame')
       check(rc['held_ticks']==(0 if mode=='imu' else min(n,3)),rc)
       if mode in ('drop1','drop3'):
        check(rc['armed'] and rc['phase']==2 and rc['walk_frames']>st['walk_frames']+4 and rc['longest_gap']==n,rc)
        check(sample()['move']['applied'][0]>.01,'no return to walk')
        rpc(d,'robot.relax')
       else:check(rc['aborted'] and rc['cut_code']==1 and rc['confirmed_off'],rc)
      elif mode=='continuous':
       pulse(5.1,(.16,0.,0.),.018)
       check(sample()['move']['requested'][0]>.119,'premature speed reset')
       st=step()
       check(st['phase']==2 and st['armed'] and st['walk_frames']>=260 and not st['walk_timer'],st)
       pulse(7.2)
       st=step()
       check(st['phase']==2 and st['armed'] and st['walk_frames']>=610,st)
       pulse(.32,(0.,0.,-.28),.018)
       check(sample()['move']['applied'][2]<-.01,'resumed manual input missing')
       rpc(d,'robot.relax')
      elif mode in ('feedback','write'):
       marker=d/('fixture-stale' if mode=='feedback' else 'fixture-bus-error')
       marker.touch()
       pulse(.14,(.06,0.,0.),.018) if mode=='feedback' else time.sleep(.051)
       marker.unlink()
      else:raise ValueError(mode)
    time.sleep(.19)
    stop=step()
    check(not stop['armed'] and stop['aborted'] and stop['phase']==9 and stop['confirmed_off'],stop)
    check(stop['walk_frames']==0 if mode in ('inclined','arm_timeout') else stop['walk_frames']>=20,stop)
    if mode=='feedback':check(stop['guard_mask']&4,stop)
    if mode=='feedback':check(stop['held_ticks']>=1,stop)
    if mode in ('feedback','write'):check(stop['cut_code']!=3,stop)
    pulse(.2)
    check(not press(True),'rearm')
    inspect(p)
    for i in range(4):
     v=sample()
     check(v["safety"]["limp"] and v['policy']=='held' and v['move']['applied']==[0,0,0],(v['move'],v['policy'],v['safety']['limp']))
    return dict(mode=mode,stages=steps,locked=True,limp_frames=4,denials=len(denied),checks=checks,cycles=stop['cycles'],ort_loaded=False,confirmed_off=stop['confirmed_off'],walk_frames=stop['walk_frames'],input_frames=stop['input_frames'],cut=stop['cut_code'],mask=stop['guard_mask'],home_pauses=stop['home_pauses'],held=stop['held_ticks'],gap=stop['longest_gap'],max_walk_write_us=stop['max_walk_write_us'])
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
