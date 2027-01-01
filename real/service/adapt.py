"""Generate the trial daemon in the disposable pinned cache only."""
from pathlib import Path
import sys,subprocess
here=Path(__file__).resolve().parent
work=Path(sys.argv[1]).resolve()
assert work.name=='src' and (work/'.private-md69-build').is_file()
subprocess.run([sys.executable,"-I","-B",here.parent/"profile_build.py",work],check=True)
def read(p):return p.read_text(encoding='utf8')
src=work/'robotd/src'
dc=work/'duck-control/src'
io=dc/'io.rs'
text=read(work.parent/'input/runtime69/duck-control/src/io.rs')
mark='impl RobotIo for FakeIo {'
assert text.count(mark)==1
io.write_text(text.replace(mark,mark+'''
    // Test double only. Real Feetech feedback and torque state remain untouched.
    fn feetech_control_status(&self)->Option<crate::feetech::FeetechControlStatus>{
       Some(crate::feetech::FeetechControlStatus{all_joints_fresh:!std::path::Path::new("fixture-stale").exists(),imu_mount_verified:true,imu_ready:self.imu_ready,
            torque_state_confirmed:Some(self.torque.unwrap_or(false)),joints_held:false})
    }
''').replace("io.sensors.positions = positions;","io.sensors.positions = positions;io.sensors.imu.gravity=if std::path::Path::new(\"fixture-inclined\").exists(){[0.,0.5,-0.8660254037844386]}else{[0.,0.,-1.]};").replace(
   "self.writes += 1;",'if std::path::Path::new("fixture-bus-error").exists(){return Err(IoError::Simulated)}self.writes += 1;'))
# Inject blocking register setup only in the FakeIo method.
k="self.torque_writes += 1;"
assert read(io).count(k)==1
io.write_text(read(io).replace(k,k+'if on && let Ok(n)=std::fs::read_to_string("fixture-arm-ms"){std::thread::sleep(std::time::Duration::from_millis(n.trim().parse().unwrap()));}'))
t=read(io)
k='        if self.fail_next_read {'
assert t.count(k)==1
t=t.replace(k,"""
        // Fake only. Inject actual read errors for an exact count and record any illegal write.
        let stopped=std::path::Path::new("fixture-no-write");
        self.sensors.imu.gyro=if std::path::Path::new("fixture-handling").exists(){
          std::fs::write(stopped,b"1").unwrap();
          [2.15,0.,0.]
        } else {[0.;3]};
        if !std::path::Path::new("fixture-handling").exists()&&stopped.exists(){let _=std::fs::remove_file(stopped);}
        static COUNT:std::sync::atomic::AtomicUsize=std::sync::atomic::AtomicUsize::new(0);
        if let Ok(n)=std::fs::read_to_string("fixture-drop"){
           let i=COUNT.fetch_add(1,std::sync::atomic::Ordering::SeqCst);
           if i<n.trim().parse::<usize>().unwrap(){
              std::fs::write(stopped,b"1").unwrap();
              return Err(IoError::Bus(if std::path::Path::new("fixture-imu").exists(){
                "Feetech Sync Read checksum error; missing IDs [200]".into()
              }else{"Feetech Sync Read checksum error; missing IDs [11]".into()}))
           }
        }
"""+k)
k='if std::path::Path::new("fixture-bus-error").exists()'
assert t.count(k)==1
io.write_text(t.replace(k,'if std::path::Path::new("fixture-no-write").exists(){std::fs::write("fixture-illegal",b"1").unwrap();return Err(IoError::Simulated)}'+k))
pol=dc/'policy.rs'
t=read(pol)
a=t.index("pub(crate) fn ensure_runtime()")
b=t.index("\n}",a)
t=t[:a]+'''pub(crate) fn ensure_runtime() -> Result<(),PolicyError>{
    Err(PolicyError::Inference("no ONNX runtime in this service".into()))'''+t[b:]
a=t.index('    open_from_bytes(path, &bytes)\n}')
b=t.index('#[cfg(test)]',a)
t=t[:a]+'''    Err(PolicyError::Inference("native only".into()))
}
fn open_from_bytes(_: &Path,_:&[u8])->Result<Network,PolicyError>{
    Err(PolicyError::Inference("external networks disabled".into()))
}
''' + t[b:]
assert 'Session::builder()' not in t and 'libloading::Library::new' not in t
pol.write_text(t.replace('zero-shadow-01','mdzero69-q09'))
check=src/'native_check.rs'
s=read(check).replace('fn resolve_code(', 'pub(super) fn resolve_code(')
assert s.count('pub(super) fn resolve_code(')==1
check.write_text(s)

(src/'trial.rs').write_text(read(here/'trial.rs'))
main=src/'main.rs'
s=read(main)
def change(a,b):
 global s
 assert s.count(a)==1,(a,s.count(a))
 s=s.replace(a,b)
def before(k,b):change(k,b+'\n'+k)
def after(k,b):change(k,k+'\n'+b)
after("mod md_gate;","mod trial;")
a=s.index("    if !matches!(&args.command,Some(Command::CheckWalk")
b=s.index("    if let Some(Command::CheckWalk",a)
s=s[:a]+'''    if let Err(reason)=zero_args(&args){eprintln!("zero trial refused: {reason}");return ExitCode::FAILURE;}
''' +s[b:]
a=s.index('    if let Some(user) = params::user_layer_for(&params_path)')
b=s.index('    let mut params = match Params::load(',a)
s=s[:a]+s[b:]
before('    if let Some(port) = args.port.clone() {','''
    let dir=params_path.parent().unwrap();
    let path=dir.join("walk.mdwalk");
    if params.control.hz!=50||params.bus.protocol!=params::BusProtocol::Feetech||params.safety.limp_fall||
        native_check::resolve_code(&params,&path).is_err(){eprintln!("inactive or mismatched native profile");return ExitCode::FAILURE}
    params.audio.enabled=false;
''')
# Do not emit any LED commands or write bookkeeping in fixture mode.
change('let leds = tokio::spawn(leds::run(Arc::clone(&state)));','let leds = {let st=Arc::clone(&state);tokio::spawn(async move {if !trial::BENCH.load(Ordering::SeqCst){leds::run(st).await;}})};')
change('''    let mut policy_cfg = resolve_runtime_policy(
        policy_params.resolved(),
        mode_code(policy_params.mode),
        feetech,
    );''','''    let Ok(mut policy_cfg)=native_check::resolve_code(&params,&params_path.with_file_name("walk.mdwalk")) else {
        tracing::error!("invalid native service profile");return
    };''')
before('    if let Some(reason) = state.policy_error.load_full() {\n        state.startup_step(3,','''    if !controller.as_ref().is_some_and(Controller::md_native)|| !trial::clean(){
        tracing::error!("controller load failed or runtime contamination");return
    }''')

# Take the upstream input, power, safety, walk toggle and feedback loop verbatim.
original=read(work.parent/'input/runtime69/robotd/src/main.rs')
a='    let mut was_driving = false;'
b='        state.laser_on.store(laser.active(), Ordering::Relaxed);'
assert s.count(a)==s.count(b)==original.count(a)==original.count(b)==1
s=s[:s.index('    let mut md_gate=md_gate::Gate::new();')]+original[original.index(a):original.index(b)]+s[s.index(b):]
before('        if request.method == proto::method::ROBOT_RAW_SUBSCRIBE {',read(here/'rpc.rs'))
before('    let mut was_driving = false;', '    let mut md_gate=md_gate::Gate::new();')
before('        let driving = snapshot.enabled\n            && bringup == Bringup::Ready',read(here/'entry.rs'))
before('            (true, Some(sensors)) => {','''            (true, _) if skip_native => (last_targets,policy_cfg.gain,false,"read_hold".into()),''')
before('                match controller.step(sensors, &adapted, snapshot.pose.active, dt, scale_mult) {','''                if native {controller.md_prepare(flags);}''')
before('                        policy_mouth = step.drives_mouth;', '''                        native_result=native;''')
before('                        tracing::warn!(error = %e, "inference failed; holding");','''                        if native {skip_native=true;}''')
change('        if startup_pose_ready {\n            last_targets = targets;', '''        // A native no-write result is not a torque request. Original motor
        // handling remains in charge on stop, power transition and loss of feedback.
        if startup_pose_ready && !(driving && skip_native) {
            last_targets = targets;''')
change('Ok(applied) => limits.extend(applied.limits),','''Ok(applied) => {
                    if native_result {
                      trial::WRITES.fetch_add(1,Ordering::Relaxed);
                      trial::MAX_US.fetch_max(tick_start.elapsed().as_micros() as u64,Ordering::Relaxed);
                      if command.twist.iter().any(|v|v.abs()>0.001){trial::INPUT.fetch_add(1,Ordering::Relaxed);}
                    }
                    limits.extend(applied.limits)
                },''')
before('        state.laser_on.store(laser.active(), Ordering::Relaxed);', read(here/'observe.rs'))
s+='\n'+read(work.parent/'start.rs')
assert 'trial.revoke' not in s and 'trial.allowed' not in s and 'md_gate.locked=true' not in s
for start,end in [('        let power_request = intents.take_power_request();','        // Laser tracking takes'),('        // The ramp finishing is what makes','        // Drive with a fresh sample'),('        proto::Call::RobotEnable(p) => {','        proto::Call::RobotRest =>')]:
 if start in original and end in original[original.index(start):]:
  assert original[original.index(start):original.index(end,original.index(start))] in s
exec(compile(read(here/'handlers.py'),'handlers.py','exec'))
main.write_text(s)
