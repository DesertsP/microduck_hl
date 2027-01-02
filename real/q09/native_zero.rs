//! Model-free replay backend for the pinned package. No bus or library discovery.
use crate::obs::{Action, Family, Observation};
use crate::policy::PolicyError;
use sha2::{Digest,Sha256};
use std::{path::Path,sync::{Arc,OnceLock}};
unsafe extern "C" {
 fn duck_step(p:*const f64,s:*mut f64,o:*const f64,u:*mut f64,flags:i32)->i32;
 fn duck_action(p:*const f64,s:*mut f64,o:*const f64,u:*mut f64,flags:i32,kind:i32)->i32;
 fn duck_check(p:*const f64,n:i32)->i32;
 fn duck_finished(s:*const f64)->i32;
}
const PINS: &[(&str,usize,&str,usize)]=&[/* PINS */];
const CONTRACT:&str="8ac94b3903dc8af0f75b41281fb245907c0cccf85822530ff8848c8553391f1e";
const TABLE:&str="3e701ad5608849635a665de130975db33573feb67e2eaabb2c196a6f5af3d437";
static SHARED:OnceLock<Arc<[f64]>>=OnceLock::new();
fn digest(x:&[u8])->String{Sha256::digest(x).iter().map(|v|format!("{v:02x}")).collect()}
pub(crate) fn selected(path:&Path)->bool{matches!(path.extension().and_then(|x|x.to_str()),Some("mdwalk"|"mdskill"))}
pub(crate) struct Native {
 params:Arc<[f64]>, state:Box<[f64;4096]>, pub kind:usize,
 pub flags:i32,pub status:i32,last:[f64;14],frame:usize
}
impl Native{
 pub fn load(path:&Path,bytes:&[u8])->Result<(Self,crate::deployment::Contract),PolicyError>{
   let fail=|s:&str|PolicyError::Inference(format!("{}: {s}",path.display()));
   let kind=PINS.iter().position(|x|path.file_name()==Some(x.0.as_ref())).ok_or_else(||fail("unknown native file"))?;
   if bytes.len()!=8 || digest(bytes)!=PINS[kind].2 {return Err(fail("wrong slot descriptor"))}
   for name in ["deployment-runtime.json","deployment-execution.json"]{
     if path.with_file_name(name).try_exists().map_err(|_|fail("execution profile check"))? {return Err(fail("unexpected execution profile"))}
   }
   let data=std::fs::read(path.with_file_name("deployment-contract.json")).map_err(|_|fail("missing contract"))?;
   if digest(&data)!=CONTRACT {return Err(fail("wrong contract"))}
   let parsed=serde_json::from_slice(&data).map_err(|_|fail("bad contract"))?;
   let mut c=crate::deployment::Contract::parse(&parsed).map_err(PolicyError::Inference)?;
   if !c.is_unfiltered_joint_walk()||c.scale!=1.||c.training_action_scale!=1.||c.ema_old_weight!=0.||c.firmware_p!=5{return Err(fail("wrong base contract"))}
   // Retain the verified mechanical map, identify the verified native slot explicitly.
   if kind!=0 {
     let slot=PINS[kind].0.strip_suffix(".mdskill").ok_or_else(||fail("bad slot"))?;
     c.slot=slot.into();
     c.task=format!("night01_main/{slot}");
     c.sit_ramp_s=if kind==1{3.}else{0.};
     c.command_period_s=if kind==4{Some(5.8)}else{None};
   }
   if SHARED.get().is_none(){
     let z=std::fs::read(path.with_file_name("constants.bin")).map_err(|_|fail("missing constants"))?;
     if z.len()!=30700520||digest(&z)!=TABLE{return Err(fail("table pin"))}
     let q:Vec<f64>=z.chunks_exact(8).map(|x|f64::from_le_bytes(x.try_into().unwrap())).collect();
     // SAFETY: checked immutable table length, no pointers retained.
     if unsafe{duck_check(q.as_ptr(),q.len() as i32)}!=1{return Err(fail("layout"))}
     let _=SHARED.set(q.into());
   }
   Ok((Self{params:SHARED.get().unwrap().clone(),state:Box::new([0.;4096]),kind,flags:0,status:0,last:[0.;14],frame:0},c))
 }
 pub fn frames(&self)->usize{PINS[self.kind].3}
 pub fn phase(&self)->i32{self.state[0] as i32}
 pub fn reset(&mut self){self.state.fill(0.);self.last=[0.;14];self.frame=0;self.status=0;self.flags=0}
 pub fn copy_state(&mut self,src:&Self){
   if self.kind==src.kind{self.state.copy_from_slice(&*src.state);self.status=src.status;self.last=src.last;self.frame=src.frame}
   self.flags=0
 }
 pub fn run(&mut self,obs:&Observation)->Result<Action,PolicyError>{
   let err=||PolicyError::Inference("native output withheld".into());
   if self.status==2||obs.family()!=Family::Legacy{return Err(err())}
   let x:[f64;61]=std::array::from_fn(|i|obs.as_slice()[i] as f64);
   let mut y=[0.;14];
   let flags=std::mem::take(&mut self.flags);
   // Hold the last seated request without advancing the one-shot trajectory.
   // This exercises only a bench protocol, not evidence for a loaded hold.
   if self.kind==1 && self.frame==150 && x[48]>0.5 {
     let g=x[3]*x[3]+x[4]*x[4]+x[5]*x[5];
     if flags&223!=223 || !x.iter().all(|a|a.is_finite()&&a.abs()<1000.) || !(0.8..1.2).contains(&g) || -x[5]<0.82*g.sqrt() {
        self.status=2;return Err(err())
     }
     return Ok(Action::from(self.last.map(|v|v as f32)))
   }
   // SAFETY: pinned table and exclusive, fixed-size arrays. No retained references.
   self.status=unsafe{
     if self.kind==0{duck_step(self.params.as_ptr(),self.state.as_mut_ptr(),x.as_ptr(),y.as_mut_ptr(),flags)}
     else{duck_action(self.params.as_ptr(),self.state.as_mut_ptr(),x.as_ptr(),y.as_mut_ptr(),flags,self.kind as i32)}
   };
   if self.status!=0{return Err(err())}
   self.frame+=1;
   if self.kind!=0 && (unsafe{duck_finished(self.state.as_ptr())}==1)!=(self.frame>=self.frames()){
     self.status=2;return Err(err())
   }
   if !y.iter().all(|v|v.is_finite()&&v.abs()<=3.7){self.status=2;return Err(err())}
   self.last=y;
   Ok(Action::from(y.map(|v|v as f32)))
 }
}
