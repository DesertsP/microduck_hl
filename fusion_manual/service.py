"""Generate private control.69 overlay from the exact local Q12 source. WSL only."""
from pathlib import Path
import gzip, hashlib, json, shutil, re
D=Path(__file__).resolve().parent
R=D.parent
base=Path.home()/".cache/md69-zero-replay-po8t2_ez"
old=base/"q12-expressions"
import argparse
parser=argparse.ArgumentParser()
parser.add_argument("--m03",action="store_true")
m03=parser.parse_args().m03
version="fusion-m03" if m03 else "fusion-m02"
new=base/version
src=new/"src"
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
assert digest(old/"out/aarch64-unknown-linux-gnu/release/robotd")=="3b9e8f75bd7419124894209b74345b987f000772a19af5f5f96795c7bd78c2ab"
if not src.exists():
    for sub in ("src","test"):shutil.copytree(old/sub,new/sub)
def patch(name,*pairs):
    data=(old/"src"/name).read_text().replace("mdzero69-q12","md"+version)
    for a,b in pairs:
        assert data.count(a)==1,(name,a)
        data=data.replace(a,b)
    (src/name).write_text(data)
f=R/"fusion/frozen"
manifest=json.loads((D/"manifest.json").read_bytes())
for p,h in manifest["files"].items():assert digest(R/p)==h,p
walk,sit=[gzip.decompress((f/(n+".c.gz")).read_bytes()) for n in ("walk","sit")]
assert [hashlib.sha256(x).hexdigest()for x in (walk,sit)]==json.loads((f/"lock.json").read_bytes())["sources"]
cdir=src/"duck-control/src"
gains=json.loads((R/"v2/g37/original/lock.json").read_bytes())["sources"]["merged"][1]
bridge="""
_Static_assert(sizeof(ManualSession)<=4200*sizeof(double),"session");
void fm_init(void){ const double values[12]={GAINS}; tune(values); }
int fm_walk(const double*p,double*s,const double*o,double*u,int flags,void*ctx,const long long*t){
    Pad a={t[0],t[1],t[2],(int)t[3],(int)t[4],0,0,{0,0,0}};
    a.twist[0]=clip1(o[48],.30);a.twist[1]=clip1(o[49],.18);a.twist[2]=clip1(o[50],1.30);
    /* A fall handed over by robotd has a new context. Seed the live
       owner before inhibiting movement, so the rise can renew its lease. */
    ManualSession *session=ctx;
    if(s[0]==FALLEN && !session->pad.owner && a.authorized){
        session->pad.owner=a.owner;
    }
    return manual_step(ctx,p,s,o,u,&a,flags,0,0,NULL,NULL);
}
""".replace("GAINS",",".join(map(str,gains)))
if m03:
    from brake_build import overlay
    manual=overlay()
else:
    manual=(D/"manual.c").read_text()
# In this service the recovery supervisor already checks its own authenticated
# post-fall heartbeat, owner and 500 ms deadman. The 100 ms velocity lease
# controls movement only. No synthetic samples are delivered to pad_tick.
old_lease="""        if(!a->authorized || a->stop || a->owner!=m->owner ||
           m->clock-m->sent>=100) flags&=~ENABLE_RISE;"""
assert manual.count(old_lease)==1
manual=manual.replace(old_lease, """        if(a->stop || a->emergency) flags&=~ENABLE_RISE;""")
(cdir/"native_walk.c").write_bytes(walk+b"\n"+manual.encode()+bridge.encode())
symbols=set(re.findall(r"API (?:void|int) (\w+)\(",sit.decode()))
(cdir/"fusion_seat.c").write_text("".join("#define "+k+" seat_"+k+"\n" for k in sorted(symbols))+sit.decode())
patch("duck-control/build.rs",('    let obj = out.join("walk.o");','''    println!("cargo:rerun-if-changed=src/fusion_seat.c");
    let seat=out.join("seat.o");
    assert!(Command::new(tool("CC","cc")).args(["-std=c11","-O2","-ffp-contract=off",
    "-fPIC","-fvisibility=hidden","-c","src/fusion_seat.c","-o"]).arg(&seat).status().unwrap().success());
    let obj = out.join("walk.o");'''),('            .arg(obj)','            .arg(obj).arg(seat)'))
patch("duck-control/src/lib.rs",("mod native_walk;","mod native_walk;\npub use native_walk::fusion_packet;"))
patch("duck-control/src/native_walk.rs",
('unsafe extern "C" {','''thread_local!{static INPUT:std::cell::Cell<[i64;5]>=const{std::cell::Cell::new([0;5])};}
pub fn fusion_packet(v:[i64;5]){INPUT.set(v);}
static INIT:std::sync::Once=std::sync::Once::new();
unsafe extern "C" {
    fn fm_init();
    fn seat_brake_transfer(from:*const f64,to:*mut f64)->i32;
    fn seat_duck_action(p:*const f64,s:*mut f64,o:*const f64,u:*mut f64,flags:i32,slot:i32)->i32;
    fn fm_walk(p:*const f64,s:*mut f64,o:*const f64,u:*mut f64,flags:i32,ctx:*mut f64,t:*const i64)->i32;'''),
('    fn duck_step(p: *const f64, s: *mut f64, o: *const f64, u: *mut f64, flags: i32) -> i32;',''),
('    state: Box<[f64; 4096]>,','    state: Box<[f64; 4096]>,\n    session: Box<[f64;4200]>,'),
('        let fail = |s: &str|','        INIT.call_once(||unsafe {fm_init()});\n        let fail = |s: &str|'),
('                state: Box::new([0.; 4096]),','                state: Box::new([0.; 4096]),session: Box::new([0.;4200]),'),
('self.state.fill(0.);','self.state.fill(0.);self.session.fill(0.);'),
('self.state.copy_from_slice(&*src.state);','self.state.copy_from_slice(&*src.state);self.session.copy_from_slice(&*src.session);'),
('    pub fn frames(&self)', '''    pub fn handover(&mut self,seat:&Self,obs:&Observation)->Result<(),PolicyError>{
        if seat.kind!=1 || self.kind!=0 || seat.state[902]<0.5 || seat.status!=0 ||
          unsafe{seat_brake_transfer(seat.state.as_ptr(),self.state.as_mut_ptr())}!=1 {
           self.status=2;return Err(PolicyError::Inference("Fusion brake handover refused".into()))
        }
        self.state[3200]=1.;
        for i in 0..14{self.state[3208+i]=obs.as_slice()[34+i] as f64;}
        Ok(())
    }
    pub fn frames(&self)'''),
('                duck_step(','                fm_walk('),
('                    flags,\n                )\n            } else {','''                    flags,self.session.as_mut_ptr(),INPUT.get().as_ptr(),
                )
            } else if self.kind==1 {
                seat_duck_action(self.params.as_ptr(),self.state.as_mut_ptr(),x.as_ptr(),y.as_mut_ptr(),flags,1)
            } else {'''))
patch("duck-control/src/policy.rs",('        let network = match net {\n            Net::Walk => &mut self.walk,','''        let returning=net==Net::Walk && self.active==Some(Net::SitStand);
        if returning {
            if let (Backend::Native(dst),Some(Backend::Native(seat)))=(&mut self.walk.backend,self.sitstand.as_ref().map(|n|&n.backend)){
                let flags=dst.flags;
                dst.reset();
                dst.flags=flags;
                dst.handover(seat,observation)?;
                self.active=Some(net);
                return self.walk.run(observation);
            }
        }
        let network = match net {
            Net::Walk => &mut self.walk,'''))

patch("robotd/src/intents.rs",("    pub twist_age: Duration,","    pub twist_age: Duration,\n    pub fusion_at_us:u64,"),
("            twist_age: Duration::from_micros(now.saturating_sub(twist.at_us)),","            fusion_at_us:twist.at_us,\n            twist_age: Duration::from_micros(now.saturating_sub(twist.at_us)),"))
patch("robotd/src/main.rs",("                    controller.md_manual(flags,slot);",'''                    let (owner,_)=action::session();
                    let stamp=snapshot.fusion_at_us;
                    let age=snapshot.twist_age.as_micros() as u64;
                    let live=owner!=0 && age < params.safety.deadman_ms.min(100)*1000 && stamp!=0;
                    duck_control::fusion_packet([((stamp+age)/1000) as i64,(stamp/1000) as i64,stamp as i64,
                        ((owner%2147483646)+1) as i64,live as i64]);
                    controller.md_manual(flags,slot);'''))
patch("robotd/src/trial.rs",('"control.69-actions"','"fusion-manual-actions"'))
(new/"build.sh").write_text((old/"build.sh").read_text().replace("q12-expressions",version).replace("mdzero69-q12","md"+version).replace("-j1","-j4").replace("for mode in host arm","for mode in arm host"))
(new/"fixture.py").write_text((base/"q12-first-wave/fixture12.py").read_text().replace("mdzero69-q12","md"+version))


def extend(name, before, after):
    path=src/name
    text=path.read_text()
    assert text.count(before)==1,(name,before)
    path.write_text(text.replace(before,after))

extend("duck-control/src/native_walk.rs",
    "    pub fn handover(&mut self", '''    pub fn begin_external_fall(&mut self) {
        self.reset();
        self.state[0]=1.; // FALLEN
        self.state[3600]=1.; // DOWN_R
    }
    pub fn handover(&mut self''')
extend("duck-control/src/policy.rs",
    " pub fn field_grant(&mut self,health:i32){", ''' pub fn begin_external_fall(&mut self){
    if let Backend::Native(n)=&mut self.walk.backend {
        n.begin_external_fall();
        self.active=Some(Net::Walk);
    }
 }
 pub fn field_grant(&mut self,health:i32){''')
patch("robotd/src/control.rs")
extend("robotd/src/control.rs",
    " pub fn field_reason(&self)", ''' pub fn begin_external_fall(&mut self,pose:&[f64;NUM_JOINTS]){
    self.forget();
    self.seed_from_pose(pose);
    self.policy.begin_external_fall();
 }
 pub fn field_reason(&self)''')
patch("robotd/src/rise.rs",
    (" pub fn active(&self)->bool{self.event!=0}", ''' pub fn active(&self)->bool{self.event!=0}
 // External fall while an authorized HOME ramp or a named action owns the robot.
 // Use the same device lease and post-fall heartbeat as normal walk recovery.
 pub fn begin_external(&mut self,ms:u64)->bool {
    if !self.enabled || self.failed || self.active(){return false}
    let (dev,generation)=action::session();
    let now=proto::clock::monotonic_ns();
    if dev==0 || now.saturating_sub(trial::LAST_PAD.load(Acquire))>ms.saturating_mul(1_000_000){
        return false
    }
    let present=if trial::BENCH.load(Acquire){
        std::path::Path::new("fixture-pad").is_file()
    }else{
        use std::os::unix::fs::MetadataExt;
        std::fs::metadata("/dev/input/js0").is_ok_and(|m|m.ino()==dev)
            && !std::path::Path::new("/dev/input/js1").exists()
    };
    if !present{return false}
    self.observed=true;
    self.event=now;
    self.device=dev;
    self.generation=generation;
    self.gap=Gap{last_good:now,..Gap::default()};
    REASON.store(0,Relaxed);
    DIRECTION.store(0,Relaxed);
    self.phase(1);
    true
 }'''))
extend("robotd/src/main.rs","    let mut was_driving = false;",'''    let mut was_driving = false;
    let mut fusion_home_generation:Option<u64>=None;''')
extend("robotd/src/main.rs","        let power_request = intents.take_power_request();",'''        let power_request = intents.take_power_request();
        match power_request {
            Some(intents::PowerRequest::Init) => {
                fusion_home_generation=Some(intents.snapshot().enable_generation);
            }
            Some(_) => fusion_home_generation=None,
            None => {}
        }''')
extend("robotd/src/main.rs",'''        if feetech {
            // Keep the guard at its original point in the tick.''','''        // Transfer a confirmed fall from HOME or a named action before the
        // normal upright-entry guard can prevent the recovery policy running.
        let homing_fall=matches!(bringup,Bringup::Homing{..}) &&
            (snapshot.enabled || fusion_home_generation==Some(snapshot.enable_generation));
        let skill_fall=snapshot.enabled && bringup==Bringup::Ready &&
            controller.as_ref().is_some_and(|c|c.busy() || c.md_state().is_some_and(|m|m.0>0))
            && controller.as_ref().is_some_and(|c|!c.md_state().is_some_and(|m|m.0==8 && m.2==0));
        if feetech && safety.fallen() && (homing_fall || skill_fall)
            && !powered_off && !rebooting && !shutdown && !rest && !pickup_paused
            && !in_limp_fall && shutdown_sit.is_none() && shutdown_rest.is_none()
            && pending_swap.is_none() && mode_change.is_none()
            && controller.as_ref().is_some_and(Controller::md_native)
            && fresh.is_some() && imu_warm
            && safety.feetech_control_status().is_some_and(|n|n.imu_ready &&
                n.imu_mount_verified && n.all_joints_fresh && !n.joints_held &&
                n.torque_state_confirmed==Some(true))
            && field.begin_external(params.safety.deadman_ms)
        {
            if !intents.activate_fusion_recovery(snapshot.enable_generation,snapshot.enabled){
                field.idle();
            }else{
            let sample=fresh.as_ref().expect("fresh recovery sample");
            controller.as_mut().unwrap().begin_external_fall(&sample.positions);
            operator.ended();
            hold=sample.positions;
            bringup=Bringup::Ready;
            fusion_home_generation=None;
            snapshot=intents.snapshot();
            policy_enable_generation=snapshot.enable_generation;
            policy_enable_latched=true;
            tracing::warn!(homing=homing_fall,"Fusion external fall handover");
            }
        }
        if !matches!(bringup,Bringup::Homing{..}){fusion_home_generation=None;}

        if feetech {
            // Keep the guard at its original point in the tick.''')
extend("robotd/src/main.rs", "            if reset_on_resume(stopped_driving_at, tick_start)",
       "            if !field.active() && reset_on_resume(stopped_driving_at, tick_start)")
extend("robotd/src/intents.rs","    pub fn request_init(&self) {",'''    pub fn activate_fusion_recovery(&self,generation:u64,enabled:bool)->bool{
        let expected=(generation<<1)|u64::from(enabled);
        let next=if enabled{expected}else{expected.wrapping_add(3)};
        self.enabled.compare_exchange(expected,next,Ordering::Relaxed,Ordering::Relaxed).is_ok()
    }

    pub fn request_init(&self) {''')
# Keep the previous recovery owner when the fall comes from a native action.
# The ordinary field session now owns both the action and HOME transfers.

fixture=new/"fixture.py"
def fixture_replace(before, after):
    data=fixture.read_text()
    assert data.count(before)==1
    fixture.write_text(data.replace(before,after))
fixture_replace("if mode!='rise_disabled':", "if mode not in ('rise_disabled','external_disabled'):")
fixture_replace("    pulse(2.12)\n", """    if mode in ('external_home','external_stop','external_disabled'):
     pulse(.25)
     (d/'fixture-fall').write_text('back')
     pulse(.7, gap=.02)
     r=status()['rise']
     if mode=='external_disabled':
      check(r['attempts']==0 and r['writes']==0,r)
     else:
      check(r['attempts']==1 and r['writes']>0 and r['phase'] in (2,5),r)
      if mode=='external_home':
       (d/'fixture-fall').write_text('upright')
       pulse(1.6,gap=.02)
       r=status()['rise']
       check(r['completed']==1,r)
     rpc(d,'robot.relax')
     pulse(.4,gap=.02)
     check(status()['confirmed_off'],'relax')
     return dict(mode=mode,rise=r,confirmed_off=True)
    pulse(2.12)
""")
fixture_replace("     if mode.startswith('rise_'):", """     if mode in ('external_skill','external_walk','external_slow','external_lost'):
      if mode=='external_skill':
       check(skill('kick_left')['result']['accepted'],'start kick')
       pulse(.2,gap=.02)
      (d/'fixture-fall').write_text('back')
      pulse(.8,gap=.125 if mode=='external_slow' else .02)
      r=status()['rise']
      check(r['attempts']==1 and r['writes']>0 and r['phase'] in (2,5),r)
      if mode=='external_lost':
       (d/'fixture-pad').unlink()
       pulse(.7,gap=.02)
       r=status()['rise']
       check(r['phase']==7 and r['completed']==0,r)
       (d/'fixture-pad').touch()
       pulse(.3,gap=.02)
       check(status()['rise']['writes']==r['writes'],'resume after disconnect')
      else:
       (d/'fixture-fall').write_text('upright')
       pulse(1.8,gap=.125 if mode=='external_slow' else .02)
       r=status()['rise']
       check(r['completed']==1,r)
      rpc(d,'robot.relax')
      pulse(.4,gap=.02)
      check(status()['confirmed_off'],'relax')
      return dict(mode=mode,rise=r,confirmed_off=True)
     if mode.startswith('rise_'):""")
