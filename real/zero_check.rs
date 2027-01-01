//! This entrypoint is dry only. No bus or daemon startup, no motion RPC.
use super::*;
use duck_control::{Sensors,policy::Net,Observation};
use serde_json::{json,Value};
type ResultE<T>=Result<T,Box<dyn std::error::Error>>;
const SKILLS:[(&str,usize,usize);6]=[("crouch",2,325),("idle_chest",3,350),("kick_left",5,175),("kick_right",6,175),("hop_stable",7,210),("roulade",8,200)];

fn series_tick(ctrl:&mut Controller,s:&Sensors,kind:usize)->ResultE<[f64;15]>{
 // Simulated authorization only. This binary has no service entry point.
 ctrl.md_prepare(if kind==0{31}else{223});
 let out=ctrl.step(s,&PolicyCommand::default(),false,0.02,1.12)?;
 if out.gain!=5 || out.drives_mouth || !out.targets.iter().all(|v|v.is_finite())
   || ctrl.md_state().map(|s|s.0)!=Some(kind){
    return Err(format!("wrong route, wanted {kind}, got {:?}, gain {}",ctrl.md_state(),out.gain).into())
 }
 Ok(out.targets)
}
pub(super) fn check(path:&Path,vectors:&Path,config:Option<&Path>)->ResultE<Value>{
 if !md_gate::self_check(){return Err("clearance lease test failed".into())}
 if path.file_name().and_then(|s|s.to_str())!=Some("walk.mdwalk") || vectors!=path.with_file_name("constants.bin"){return Err("invalid test inputs".into())}
 let setup=match config{Some(f)=>params::Params::load(f,true)?,None=>params::Params::default()};
 if config.is_some() && (setup.bus.protocol!=params::BusProtocol::Feetech||setup.control.hz!=50||setup.policy.gain!=5){
     return Err("unexpected board configuration".into())
 }
 let mut cfg=setup.policy.resolved();
 let file=|s:&str| path.with_file_name(format!("{s}.mdskill"));
 cfg.enabled=true;
 cfg.mode=params::Mode::Walk;
 cfg.walk=path.into();
 cfg.stand=None;
 cfg.sitstand=Some(file("sitstand"));
 cfg.ground_pick=Some(file("ground_pick"));
 cfg.kick_left=Some(file("kick_left"));
 cfg.kick_right=Some(file("kick_right"));
 cfg.roulade=Some(file("roulade"));
 cfg.gain=5;
 cfg.ground_pick_period=5.8;
 cfg.ground_pick_end_phase=1.;
 cfg.sitstand_ramp_s=3.;
 cfg.sitstand_rise_s=4.;
 cfg.skills=SKILLS.iter().map(|&(n,_,f)|params::SkillDef{
    name:n.into(),path:Some(file(n)),duration:f as f64/50.,chain:false,unwind_s:0.,
    entry_pose:params::EntryPose::Standing,command:[0.;3],unwind:[0.;3],params:Default::default()
 }).collect();
 let mut paths=PolicyPaths{walk:path.into(),stand:None,sitstand:cfg.sitstand.clone(),
      ground_pick:cfg.ground_pick.clone(),skills:cfg.skills.iter().map(|k|k.path.clone().unwrap()).collect()};
 let mut p=Policy::load(&paths,DEFAULT_STANDING_THRESHOLD)?;
 let mut context=selftrained_profile::Context::new(false);
 let gain=context.accept(&p,&cfg)?;
 let home=p.contract(Net::Walk).ok_or("no walk contract")?.home;
 let mut ctrl=try_controller_for(&cfg,setup.safety.limp_fall,None)?.ok_or("no controller")?;
 let listed=ctrl.skill_names();
 if listed!=SKILLS.map(|s|s.0.to_string()).to_vec(){return Err("unexpected actions".into())}
 let mut s=Sensors{positions:home,..Default::default()};
 s.imu.gravity=[0.,0.,-1.];
 let mut steps=0;
 let mut transitions=0;
 for (j,&(_,kind,n)) in SKILLS.iter().enumerate(){
   ctrl.reset_for_home();
   if ctrl.start_skill(j).is_ok(){return Err("cold entry".into())}
   for _ in 0..50{series_tick(&mut ctrl,&s,0)?;}
   if !ctrl.start_skill(j)?{return Err("refused".into())}
   for _ in 0..n{series_tick(&mut ctrl,&s,kind)?;}
   for _ in 0..50{series_tick(&mut ctrl,&s,0)?;}
   steps+=n+100;transitions+=2;
 }
 ctrl.reset_for_home();
 if ctrl.sit_toggle().is_ok() || ctrl.start_ground_pick().is_ok(){return Err("unsafe cold admission".into())}
 for _ in 0..50{series_tick(&mut ctrl,&s,0)?;}
 ctrl.start_ground_pick()?;
 for _ in 0..290{series_tick(&mut ctrl,&s,4)?;}
 for _ in 0..50{series_tick(&mut ctrl,&s,0)?;}
 if ctrl.sit_toggle()? !="sit"{return Err("sit".into())}
 for _ in 0..149{series_tick(&mut ctrl,&s,1)?;}
 if ctrl.sit_toggle().is_ok(){return Err("early rise".into())}
 let seated=series_tick(&mut ctrl,&s,1)?;
 for _ in 0..150{
    if series_tick(&mut ctrl,&s,1)? != seated{return Err("seat drift on replay".into())}
 }
 if ctrl.start_ground_pick().is_ok()||ctrl.start_skill(0).is_ok(){return Err("did not refuse action while seated".into())}
 if ctrl.sit_toggle()? !="stand"{return Err("rise".into())}
 for _ in 0..200{series_tick(&mut ctrl,&s,1)?;}
 for _ in 0..50{series_tick(&mut ctrl,&s,0)?;}
 steps+=940; transitions+=4;
 let mut x=[0f32;61];x[5]= -1.;
 for bad in [222,221,219,215,207,159,95]{
    p.reset();p.md_prepare(bad);
    if p.infer(&Observation::from(x),Net::Skill(0)).is_ok(){return Err("authorization accepted".into())}
    p.md_prepare(223);
    if p.infer(&Observation::from(x),Net::Skill(0)).is_ok(){return Err("reset bypass".into())}
 }
 paths.skills.push(file("handstand"));
 if Policy::load(&paths,DEFAULT_STANDING_THRESHOLD).is_ok(){return Err("foreign skill".into())}
 paths.skills.pop();
 paths.walk=path.with_file_name("policy.onnx");
 if Policy::load(&paths,DEFAULT_STANDING_THRESHOLD).is_ok(){return Err("ONNX accepted".into())}
 if std::fs::read_to_string("/proc/self/maps")?.to_lowercase().contains("libonnxruntime"){return Err("ORT loaded".into())}
 Ok(json!({"offline":true,"firmware_p":gain,"read_board_config":config.is_some(),"steps":steps,"transitions":transitions,"walk":true,"sitstand":true,"ground_pick":true,"skills":listed,"disabled":["roller_stand","handstand"],"stand":false,"ort_loaded":false,"guard_rejections":7,"seat_held_frames":150,"original_toml_written":false}))
}
