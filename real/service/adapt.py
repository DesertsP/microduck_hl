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
pol.write_text(t.replace('zero-shadow-01','mdzero69-q07'))
check=src/'native_check.rs'
s=read(check).replace('fn resolve_code(', 'pub(super) fn resolve_code(')
assert s.count('pub(super) fn resolve_code(')==1
check.write_text(s)
(src/'pad.rs').write_text(read(here/'pad.rs'))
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
after('    let mut md_gate=md_gate::Gate::new();','''    let Ok(mut trial)=trial::Trial::new() else {tracing::error!("pad trial unavailable");return};''')
before('    let mut md_gate=md_gate::Gate::new();','    let mut need_rebase=false; let mut settle=0u8; let mut gap_count=0u32; let mut last_good_write:Option<Instant>=None;')
before('        for ((ema, target), accel) in twist_ema','        if !trial.allowed()||trial.phase()!=2{twist_ema=[0.;3];}')
before('        let mut snapshot = intents.snapshot();',read(here/'entry.rs')+'''
        // Never use pre-enable positions for a post-enable trajectory.
        if std::mem::take(&mut need_rebase) {
            if let Some(measured)=fresh.as_ref() && safe && trial.allowed() && trial.phase()==1 {
                bringup=Bringup::Homing{from:measured.positions,since:tick_start,to:duck_control::deployment::home()};
            } else {trial.revoke();intents.request_relax();}
        }
        let mut setup_frame=false;
''')
before('                            tracing::warn!(\n                                ?HOME_RAMP,\n                                "robot.init: torque on, ramping to selected pose"', '''
                            setup_frame=true;
                            need_rebase=true;
                            trial.initialized();
''')
before('        if request.method == proto::method::ROBOT_RAW_SUBSCRIBE {',read(here/'rpc.rs'))
change('        let power_request = intents.take_power_request();','''        let power_request=match intents.take_power_request(){
            Some(intents::PowerRequest::Relax)=>Some(intents::PowerRequest::Relax),
            Some(intents::PowerRequest::Init) if trial.allowed()&&matches!(trial.phase(),1|3)=>Some(intents::PowerRequest::Init),
            Some(_)=>{trial.revoke();Some(intents::PowerRequest::Relax)}
            None=>None
        };''')
after('                    tracing::warn!("robot.relax: torque off");','                    trial.cut=false;')
change('        if !powered_off\n            && let (Bringup::Limp, true, true, Some(sensors)) = (','        if trial.allowed() && trial.phase()==1 && !powered_off\n            && let (Bringup::Limp, true, true, Some(sensors)) = (')
# No other torque-on paths, including automatic fall recovery or re-enable.
assert s.count('safety.set_torque(true)')==3
s=s.replace('safety.set_torque(true)','if trial.allowed() && trial.phase()==1 {safety.set_torque(true)}else{safety.set_torque(false).and_then(|_|Err(duck_control::io::IoError::Bus("trial denied torque".into()))) }')
change('if md_active && snapshot.enabled && was_driving && (!imu_warm || fresh.is_none()) {','if md_active && snapshot.enabled && was_driving && (!imu_warm || (fresh.is_none()&&!gap)) {')
before('            (true, _) if md_skip =>',"""
            (true, _) if gap&&!md_skip => {
                // Account for this control tick, never mark the sensor bits valid.
                if md_gate.flags(tick_start,0,false)&24!=24{trial.revoke();}
                (last_targets,policy_cfg.gain,false,"read_hold".into())
            }
""")
before('        if md_wrote && tick_start.elapsed() >= Duration::from_millis(20) {','        if gap||pause_home {targets=last_targets;}')
change('                    let flags=md_gate.flags(tick_start,phase,valid);','''                    let flags=if trial.allowed()&&trial.phase()==2&&phase==0&&valid&&
                         trial::bounded(adapted.twist)&&!snapshot.pose.active&&adapted.head.iter().all(|a|*a==0.){
                         md_gate.flags(tick_start,phase,valid)&31
                    }else{0};''')
change('                            if md_gate.recovering && phase==0 {md_gate.locked=true;md_skip=true;}','''                            if phase!=0||!controller.md_state().is_some_and(|(k,_,status,_)|k==0&&status==0) {
                              md_gate.locked=true;md_skip=true;trial.revoke();
                            }''')
change('        if startup_pose_ready && !(md_skip && !in_limp_fall && !powered_off && shutdown_rest.is_none()) {','''        if trial.armed&&(!trial.allowed()||md_skip||md_gate.locked||tick_start.elapsed()>=Duration::from_millis(if setup_frame {60}else{20})||
           !targets.iter().all(|x|x.is_finite())||!trial::bounded(snapshot.command.twist)||(trial.phase()!=2&&snapshot.command.twist!=[0.;3])||
           trial.phase()==2&&(!driving||(!md_wrote&&!gap))||safety.fallen()||powered_off||
           !safety.feetech_control_status().is_some_and(|v|(v.all_joints_fresh||gap)&&v.imu_ready&&v.imu_mount_verified&&!v.joints_held&&v.torque_state_confirmed==Some(true))){
              trial.revoke();
        }
        if !pause_home && !gap && !setup_frame && startup_pose_ready && trial.allowed() && !md_skip && bringup!=Bringup::Limp {''')
change('if md_active && driving {md_gate.locked=true;}','if md_active {md_gate.locked=true;trial.revoke();}')
change('Ok(applied) => limits.extend(applied.limits),','''Ok(applied) => {
                    if !applied.limits.is_empty(){trial.revoke();}else{last_good_write=Some(tick_start);}
                    if driving&&md_wrote{
                       trial::WRITES.fetch_add(1,Ordering::SeqCst);
                       trial::MAX_US.fetch_max(tick_start.elapsed().as_micros() as u64,Ordering::SeqCst);
                    }
                    if tick_start.elapsed()>=Duration::from_millis(20)||!trial.allowed(){trial.revoke();}
                    limits.extend(applied.limits)
                },''')
before('        state.laser_on.store(laser.active(), Ordering::Relaxed);','''        if trial.cut{
             intents.stop();intents.set_enabled(false);
             if safety.set_torque(false).is_ok(){
                trial.cut=false;bringup=Bringup::Limp;was_driving=false;
             }else{tracing::error!("unable to confirm torque off after trial fault")}
        }''')
before("    // The last second's counting, waiting for the book this once:",'''    if trial.cut||trial.armed||bringup!=Bringup::Limp {cut_torque_before_poweroff(&mut safety);}''')
s+='\n'+read(work.parent/'start.rs')
main.write_text(s)
