//! All motion RPCs blocked. One protected zero-velocity trial per restart.
//! This guarded release may hold HOME and walk in place only.
use super::proto;
use std::{os::unix::net::UnixDatagram,sync::atomic::{AtomicBool,AtomicU64,Ordering::*},time::{Instant,Duration},path::Path};
pub static ABORT:AtomicBool=AtomicBool::new(false);
pub static CYCLES:AtomicU64=AtomicU64::new(0);
pub static READY:AtomicBool=AtomicBool::new(false);
pub static BENCH:AtomicBool=AtomicBool::new(false);
pub static PHASE:AtomicU64=AtomicU64::new(0);
pub static ARMED:AtomicBool=AtomicBool::new(false);
pub static WRITES:AtomicU64=AtomicU64::new(0);
pub static OFF:AtomicBool=AtomicBool::new(false);
pub static MAX_US:AtomicU64=AtomicU64::new(0);
const TTL:u64=80_000_000;
const HARD:u64=14_000_000_000;
pub const ROOT:&str="/opt/robot/mdzero69-q03";
const SOCKET:&str="/run/mdzero69/trial.sock";
fn clock()->u64{proto::clock::monotonic_ns()}
pub fn clean()->bool{std::fs::read_to_string("/proc/self/maps").is_ok_and(|s|!s.to_ascii_lowercase().contains("libonnxruntime"))}
pub fn public(method:&str)->bool{matches!(method,"robot.health"|"robot.policies"|"robot.subscribe"|"robot.busStatus"|"robot.startupSubscribe"|"robot.safeToRestart"|"robot.status"|"robot.features"|"robot.info")}
pub fn status()->serde_json::Value{
 serde_json::json!({"build":"mdzero69-q03","fixture":BENCH.load(SeqCst),"cycles":CYCLES.load(SeqCst),
 "qualified":READY.load(SeqCst),"phase":PHASE.load(SeqCst),"armed":ARMED.load(SeqCst),"aborted":ABORT.load(SeqCst),
 "ort_absent":clean(),"allowed":"protected-zero","disabled":["roller_stand","handstand"],
 "walk_frames":WRITES.load(SeqCst),"max_walk_write_us":MAX_US.load(SeqCst),"confirmed_off":OFF.load(SeqCst)})
}
#[derive(Default,Clone)]
struct Lease{born:u64,last:u64,start:u64,phase:u8,walk_at:u64}
impl Lease {
 fn receive(&mut self,b:&[u8],now:u64)->bool{
   if b.len()!=18||b[17]!=3{return false}
   let t=u64::from_le_bytes(b[..8].try_into().unwrap());
   let s=u64::from_le_bytes(b[8..16].try_into().unwrap());
   let q=b[16];
   if t<self.born||t>s||s>now||now-s>TTL||now-t>HARD||s<=self.last||
    (self.phase>0&&(t!=self.start||now.saturating_sub(self.last)>TTL))||
    !matches!((self.phase,q),(0,1)|(1,1)|(1,2)|(2,2)|(2,3)|(3,3)){return false}
   if q==2&&self.phase==1{self.walk_at=now;}
   self.start=t;self.last=s;self.phase=q;true
 }
 fn fresh(&self,now:u64)->bool{
   self.phase>0&&now>=self.last&&now-self.last<=TTL&&now-self.start<=HARD&&
   (self.phase!=2||now-self.walk_at<=5_000_000_000)
 }
}
pub struct Trial{socket:Option<UnixDatagram>,lease:Lease,last_tick:Option<Instant>,stable:usize,pub armed:bool,pub cut:bool}
impl Trial{
 pub fn new()->std::io::Result<Self>{
   let s=UnixDatagram::bind(if BENCH.load(SeqCst){"fixture-trial.sock"}else{SOCKET})?;
   s.set_nonblocking(true)?;
   let socket=Some(s);
   Ok(Self{socket,lease:Lease{born:clock(),..Default::default()},last_tick:None,stable:0,armed:false,cut:false})
 }
 pub fn revoke(&mut self){
   ABORT.store(true,SeqCst);READY.store(false,SeqCst);PHASE.store(9,SeqCst);
   if self.armed{self.cut=true}
   self.armed=false;ARMED.store(false,SeqCst)
 }
 pub fn allowed(&self)->bool{
   self.armed&&!ABORT.load(SeqCst)&&self.lease.fresh(clock())
 }
 pub fn phase(&self)->u8{self.lease.phase}
 pub fn initialized(&mut self){self.last_tick=Some(Instant::now());}
 pub fn tick(&mut self,tick:Instant,safe:bool,off:bool,home:bool)->u8{
   CYCLES.fetch_add(1,Relaxed);
   if self.socket.is_none(){return 0}
   let timed=self.last_tick.replace(tick).is_none_or(|t|tick.saturating_duration_since(t)<=Duration::from_millis(36))
      &&tick.elapsed()<Duration::from_millis(20);
   if ABORT.load(SeqCst)||self.armed&&(!safe||!timed||!self.lease.fresh(clock())){self.revoke();return 0}
   if !self.armed{
     self.stable=if safe&&off&&timed{self.stable.saturating_add(1)}else{0};
     READY.store(self.stable>=50,SeqCst);
   }
   let old=self.phase();
   for _ in 0..16 {
     let mut buf=[0u8;19];
     match self.socket.as_ref().unwrap().recv(&mut buf){
        Ok(n)=>{
          if !self.lease.receive(&buf[..n],clock())||(!self.armed&&self.stable<50)||
             (self.phase()==2&&old==1&&!home)||self.phase()>old+1{self.revoke();return 0}
        }
        Err(e) if e.kind()==std::io::ErrorKind::WouldBlock=>break,
        Err(_)=>{self.revoke();return 0}
     }
   }
   if self.phase()==old{return 0}
   self.armed=true;ARMED.store(true,SeqCst);READY.store(false,SeqCst);
   PHASE.store(self.phase().into(),SeqCst);self.phase()
 }
}
pub fn protected(path:&Path,dir:bool)->bool{
 use std::os::unix::fs::MetadataExt;
 std::fs::symlink_metadata(path).is_ok_and(|m|m.uid()==0&&m.mode()&0o022==0&&if dir{m.is_dir()}else{m.is_file()})
}
pub fn checks()->bool{
 let msg=|t:u64,s:u64,q:u8|{let mut b=[0;18];b[..8].copy_from_slice(&t.to_le_bytes());b[8..16].copy_from_slice(&s.to_le_bytes());b[16]=q;b[17]=3;b};
 let mut l=Lease{born:90,..Default::default()};
 if l.receive(&msg(89,100,1),101)||l.receive(&msg(100,101,2),101)||l.receive(&msg(100,102,1),101)
 ||l.receive(&[0;19],101)||!l.receive(&msg(100,101,1),102)||l.receive(&msg(100,101,1),102)||
 l.receive(&msg(100,104,3),105)||l.receive(&msg(100,106,2),107+TTL)||l.receive(&msg(103,104,1),105)
 ||!l.receive(&msg(100,104,2),105)||!l.fresh(104+TTL)||l.fresh(105+TTL)||l.receive(&msg(100,106,4),107)
 ||l.receive(&msg(100,105,1),106)||!l.receive(&msg(100,108,3),109)||l.receive(&msg(100,112,2),113){return false}
 let mut x=msg(100,111,3);x[17]=1;
 if l.receive(&x,112)||l.fresh(101+HARD){return false}
 ["robot.init","robot.enable","robot.do","robot.loadPolicy","robot.move","robot.busCommand","robot.setSkill","robot.shutdown"].iter().all(|m|!public(m))&&clean()
}
