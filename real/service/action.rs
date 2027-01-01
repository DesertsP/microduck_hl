//! A deliberate command from the paired controller is the operator's
//! confirmation of clearance for that named action only. No clearance is
//! inferred from IMU attitude. No inference writes permissions into walk.
use std::sync::atomic::{AtomicU64, Ordering::*};
use super::trial;

pub const NAMES:[&str;9]=["walk","sit_toggle","crouch","idle_chest","ground_pick","kick_left","kick_right","hop_stable","roulade"];
pub fn slot(s:&str)->usize{NAMES.iter().position(|n|*n==s).unwrap_or(0)}
static SOURCE:AtomicU64=AtomicU64::new(0);
static PRESSED:[AtomicU64;9]=[const {AtomicU64::new(0)};9];
static RUNNING:AtomicU64=AtomicU64::new(0);
static CANCEL:AtomicU64=AtomicU64::new(0);
static FRAMES:[AtomicU64;9]=[const {AtomicU64::new(0)};9];
static LIMITS:[AtomicU64;9]=[const {AtomicU64::new(0)};9];
static REVOKED:AtomicU64=AtomicU64::new(0);
static FAILED:AtomicU64=AtomicU64::new(0);
static DENIED:AtomicU64=AtomicU64::new(0);
pub fn seen(dev:u64){
    let prev=SOURCE.swap(dev,SeqCst);
    if prev!=dev && prev!=0 {cancel()}
    trial::pad_seen()
}
pub fn cancel(){
    CANCEL.fetch_add(1,SeqCst);
    for p in &PRESSED{p.store(0,SeqCst)}
    RUNNING.store(0,SeqCst)
}
pub fn request(skill:&str,queue:impl FnOnce()->bool)->bool{
    let k=slot(skill);
    let source=SOURCE.load(SeqCst);
    if k==0||source==0{return false}
    PRESSED[k].store(source,SeqCst);
    let ok=queue();
    if !ok{PRESSED[k].store(0,SeqCst)}
    ok
}
#[derive(Default)]
pub struct Action{slot:usize,dev:u64,session:u64}
impl Action{
    pub fn start<T>(&mut self,name:&str,run:impl FnOnce()->Result<T,&'static str>)->Result<T,&'static str>{
        let k=slot(name);
        let session=CANCEL.load(SeqCst);
        let dev=PRESSED[k].swap(0,SeqCst);
        if k==0 || dev==0 || dev!=SOURCE.load(SeqCst){
            DENIED.fetch_add(1,Relaxed);return Err("no matching manual request")
        }
        let result=run();
        if result.is_ok(){
            self.slot=k;self.dev=dev;self.session=session;
            RUNNING.store(k as u64,Relaxed);
        }else{DENIED.fetch_add(1,Relaxed);}
        result
    }
    pub fn finish(&mut self){
        self.slot=0; RUNNING.store(0,Relaxed)
    }
    pub fn ended(&mut self){
        if self.slot!=0{self.finish()}
    }
    pub fn authorized(&mut self,enabled:bool,ms:u64)->usize{
        if self.slot==0{return 0}
        if !enabled||self.session!=CANCEL.load(SeqCst)||self.dev!=SOURCE.load(SeqCst)
         ||super::proto::clock::monotonic_ns().saturating_sub(trial::LAST_PAD.load(SeqCst))>ms.saturating_mul(1_000_000) {
           REVOKED.fetch_add(1,Relaxed);self.finish();
        }
        self.slot
    }
    pub fn written(&mut self,k:usize,limited:bool){
        if k>=9{return}
        FRAMES[k].fetch_add(1,Relaxed);
        if limited{LIMITS[k].fetch_add(1,Relaxed);}
        if k==0{self.ended()}
    }
    pub fn failure(&mut self){
        if self.slot>0{FAILED.fetch_add(1,Relaxed);self.finish();}
    }
}
pub fn report()->serde_json::Value{
    serde_json::json!({"names":NAMES,"current":RUNNING.load(Relaxed),
      "frames":FRAMES.each_ref().map(|v|v.load(Relaxed)),"limited":LIMITS.each_ref().map(|v|v.load(Relaxed)),
      "revoked":REVOKED.load(Relaxed),"failed":FAILED.load(Relaxed),"denied":DENIED.load(Relaxed)})
}
