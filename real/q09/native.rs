//! Statically linked controller. No plugins, serialized code, or unchecked coefficient sizes.
use crate::obs::{Action, Family, Observation};
use crate::policy::PolicyError;
use sha2::{Digest,Sha256};
use std::path::Path;
unsafe extern "C" {
    fn md_frame(p:*const f64,s:*mut f64,o:*const f64,u:*mut f64,kind:i32,flags:i32)->i32;
}
const PINS: &[(&str,usize,&str,usize)]=&[/* PINS */];
const CONTRACT:&str="8ac94b3903dc8af0f75b41281fb245907c0cccf85822530ff8848c8553391f1e";
fn digest(bytes:&[u8])->String { Sha256::digest(bytes).iter().map(|v|format!("{v:02x}")).collect() }
pub(crate) fn selected(path:&Path)->bool{
    matches!(path.extension().and_then(|s|s.to_str()),Some("mdwalk"|"mdskill"))
}
pub(crate) struct Native {
    params:Box<[f64]>, state:Box<[f64;4096]>, pub kind:usize,
    pub flags:i32,pub status:i32,
}
impl Native{
    pub fn load(path:&Path,bytes:&[u8])->Result<(Self,crate::deployment::Contract),PolicyError>{
        let fail=|s:&str|PolicyError::Inference(format!("{}: {s}",path.display()));
        let kind=PINS.iter().position(|x|path.file_name()==Some(x.0.as_ref())).ok_or_else(||fail("unknown native file"))?;
        let (_,len,hash,_)=PINS[kind];
        if bytes.len()!=len*8 || digest(bytes)!=hash {return Err(fail("coefficient pin failed"))}
        for name in ["deployment-runtime.json","deployment-execution.json"]{
            if path.with_file_name(name).try_exists().map_err(|_|fail("execution profile check"))?{
                return Err(fail("unexpected execution profile"))
            }
        }
        let data=std::fs::read(path.with_file_name("deployment-contract.json")).map_err(|_|fail("missing HD1910 contract"))?;
        if digest(&data)!=CONTRACT {return Err(fail("contract pin failed"))}
        let parsed=serde_json::from_slice(&data).map_err(|_|fail("bad contract"))?;
        let c=crate::deployment::Contract::parse(&parsed).map_err(PolicyError::Inference)?;
        if !c.is_unfiltered_joint_walk()||c.scale!=1.||c.training_action_scale!=1.||c.ema_old_weight!=0.||c.firmware_p!=5{
            return Err(fail("wrong base contract"))
        }
        let params=bytes.chunks_exact(8).map(|v|f64::from_le_bytes(v.try_into().unwrap())).collect();
        Ok((Self{kind,params,state:Box::new([0.;4096]),flags:0,status:0},c))
    }
    pub fn frames(&self)->usize{ PINS[self.kind].3 }
    pub fn phase(&self)->i32{if self.kind==0 {self.state[0] as i32}else{0}}
    pub fn reset(&mut self){self.state.fill(0.); self.status=0;self.flags=0;}
    pub fn copy_state(&mut self,other:&Self){
        if self.kind==other.kind {self.state.copy_from_slice(&*other.state);self.status=other.status}
        self.flags=0;
    }
    pub fn run(&mut self,obs:&Observation)->Result<Action,PolicyError>{
        let err=||PolicyError::Inference("native output withheld".into());
        if self.status==2||obs.family()!=Family::Legacy {return Err(err())}
        let x:[f64;61]=std::array::from_fn(|i|obs.as_slice()[i] as f64);
        let mut y=[0.;14];
        let flags=std::mem::take(&mut self.flags);
        // SAFETY: exact pinned lengths/content, caller-exclusive fixed arrays, no retained pointers.
        self.status=unsafe{md_frame(self.params.as_ptr(),self.state.as_mut_ptr(),x.as_ptr(),y.as_mut_ptr(),self.kind as i32,flags)};
        if self.status!=0 {return Err(err())}
        if !y.iter().all(|v|v.is_finite() && v.abs()<=3.7){self.status=2;return Err(err())}
        Ok(Action::from(y.map(|v|v as f32)))
    }
}
