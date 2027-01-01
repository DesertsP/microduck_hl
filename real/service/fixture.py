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
    while not (d/'fixture-trial.sock').exists() and time.monotonic()<deadline and p.poll() is None:time.sleep(.03)
    check(p.poll() is None and (d/'fixture-trial.sock').exists(),'mock boot')
    st=status()
    check(st['fixture'] and not st['armed'] and st['ort_absent'],'not isolated')
    inspect(p)
    routes=rpc(d,'robot.policies')['result']
    check('.onnx' not in json.dumps(routes).lower() and 'walk.mdwalk' in json.dumps(routes),'wrong policy list '+str(routes)[:160])
    denied=['robot.init','robot.do','robot.enable','robot.move','robot.loadPolicy','robot.setSkill','robot.busCommand','robot.shutdown','robot.setMode','robot.rebootMotors']
    for m in denied:check('locked protected-zero' in str(rpc(d,m,{'on':True})),m)
    while not status()['qualified'] and time.monotonic()<deadline:
     time.sleep(.04)
    check(status()['qualified'] and not status()['armed'],'no steady observation')
    inspect(p)
    steps=[]
    with socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM) as lease:
     lease.settimeout(.035)
     lease.connect(str(d/'fixture-trial.sock'))
     t=time.monotonic_ns()
     def send(stage):
      now=time.monotonic_ns()
      lease.send(struct.pack('<QQBB',t,now,stage,3))
     def pulse(q,period):
      until=time.monotonic()+period
      while time.monotonic()<until:
       send(q)
       time.sleep(.012)
      st=status()
      steps.append((q,st['phase'],st['cycles']))
      check(st['armed'] and st['phase']==q and not st['aborted'],st)
     if mode=='inclined':
      pulse(1,2.45)
      check(not status()['confirmed_off'],'mock HOME not energized')
      send(2)
     elif mode=='arm_timeout':send(1)
     elif mode=='premature':send(2)
     else:
      pulse(1,2.45)
      pulse(2,.52)
      check(status()['walk_frames']>=20 and not status()['confirmed_off'],'walk output missing')
      if mode=='normal':
       pulse(3,2.35)
       send(0)
      elif mode=='estop':rpc(d,'robot.stop')
      elif mode=='stale':pass
      elif mode in ('feedback','write'):
       marker=d/('fixture-stale' if mode=='feedback' else 'fixture-bus-error')
       marker.touch()
       for i in range(7):
        send(2)
        time.sleep(.012)
       marker.unlink()
      else:raise ValueError(mode)
     time.sleep(.18)
     stop=status()
     check(stop['aborted'] and not stop['armed'] and stop['phase']==9 and stop['confirmed_off'],stop)
     check(stop['walk_frames']==0 if mode in ('premature','inclined','arm_timeout') else stop['walk_frames']>=20,stop)
     send(1)
     time.sleep(.07)
     check(not status()['armed'] and status()['aborted'],'rearm')
     inspect(p)
     with socket.socket(socket.AF_UNIX) as client:
      client.settimeout(1)
      client.connect(str(d/'bench.sock'))
      client.sendall(b'{"jsonrpc":"2.0","id":1,"method":"robot.subscribe","params":{}}\n')
      f=client.makefile('rb')
      check('result' in json.loads(f.readline()),'subscribe')
      for i in range(6):
       v=json.loads(f.readline())['params']
       check(v["safety"]["limp"] and v['policy']=='held' and v['move']['applied']==[0,0,0],'not relaxed')
     return dict(mode=mode,stages=steps,locked=True,limp_frames=6,denials=len(denied),checks=checks,cycles=stop['cycles'],ort_loaded=False,confirmed_off=stop['confirmed_off'],walk_frames=stop['walk_frames'],max_walk_write_us=stop['max_walk_write_us'])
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
