const IDLE_NS:u64=200_000_000;
const MOVE_NS:u64=80_000_000;
// HOME is a supervised transition. Walking renews only on real pad frames.
const HOME_TIMEOUT:u64=14_000_000_000;
pub static GUARD_MASK:AtomicU64=AtomicU64::new(0);
static HOME_OK:AtomicBool=AtomicBool::new(false);
static SENT:AtomicU64=AtomicU64::new(0);
static REASON:AtomicU64=AtomicU64::new(0);
#[derive(Default,Copy,Clone)]
struct Pad {
 stamp:u64, centered:u64, dev:u64, edge:u8, at:u64, twist:[f64;3]
}
static PAD:std::sync::Mutex<Pad>=std::sync::Mutex::new(Pad{stamp:0,centered:0,dev:0,edge:0,at:0,twist:[0.;3]});
impl Pad {
 fn alive(&self,now:u64)->bool{
   self.stamp>0 && now>=self.stamp && now-self.stamp<=if self.twist==[0.;3]{IDLE_NS}else{MOVE_NS}
 }
 fn neutral(&self,now:u64)->bool{
   self.alive(now)&&self.centered>0&&now>=self.centered+150_000_000&&self.twist==[0.;3]
 }
}
fn shape([x,y,z]:[f64;3])->[f64;3]{
 let scale=((x/if x>=0.{0.12}else{0.06}).powi(2)+(y/0.06).powi(2)+(z/0.4).powi(2)).sqrt().max(1.);
 [x/scale,y/scale,z/scale]
}
pub fn bounded([x,y,z]:[f64;3])->bool{
 (-0.060001..=0.120001).contains(&x)&&y.abs()<=0.060001&&z.abs()<=0.400001
}
pub fn halt(){
 let mut p=PAD.lock().unwrap();
 if ARMED.load(SeqCst)||p.edge!=0||PHASE.load(SeqCst)!=0{ABORT.store(true,SeqCst);}
 *p=Pad::default();
}
// Only systemd's local padd and a present Bluetooth DualSense. No client-supplied identity.
pub fn device(uid:u32,pid:Option<i32>)->Option<u64>{
 use std::os::unix::fs::MetadataExt;
 if BENCH.load(SeqCst){return Path::new("fixture-pad").is_file().then_some(1)}
 if uid!=985{return None}
 let dir=Path::new("/proc").join(pid?.to_string());
 if std::fs::read_link(dir.join("exe")).ok()?!=Path::new("/opt/robot/feetech-ft5-r5/padd")
  || !std::fs::read_to_string(dir.join("cgroup")).ok()?.lines().any(|x|x=="0::/system.slice/padd.service"){return None}
 let js=Path::new("/sys/class/input/js0/device");
 if Path::new("/dev/input/js1").exists() ||
 std::fs::read_to_string(js.join("name")).ok()?.trim()!="DualSense Wireless Controller"||
 std::fs::read_to_string(js.join("id/bustype")).ok()?.trim()!="0005"{return None}
 Some(std::fs::metadata("/dev/input/js0").ok()?.ino())
}
pub fn command(dev:u64,method:&str,args:Option<&serde_json::Value>,call:bool)->bool{
 let now=clock();
 let mut p=PAD.lock().unwrap();
 let phase=PHASE.load(SeqCst);
 if ABORT.load(SeqCst)||phase>2{return false}
 if (phase!=0||p.edge!=0)&&(!p.alive(now)||p.dev!=dev){ABORT.store(true,SeqCst);return false}
 if method=="robot.move"&&!call{
   let Some(m)=args.and_then(|j|serde_json::from_value::<proto::MoveParams>(j.clone()).ok()) else {return false};
   let raw=[m.vx,m.vy,m.vyaw];
   if !raw.iter().all(|v|v.is_finite()&&v.abs()<10.){return false}
   if raw!=[0.;3]{p.centered=0}
   else if p.centered==0||!p.alive(now)||p.dev!=dev{p.centered=now}
   p.dev=dev;p.stamp=now;p.twist=shape(raw);
   return true
 }
 if !call{return false}
 if method=="robot.enable"&&args.is_some_and(|j|j.get("toggle").and_then(|v|v.as_bool())==Some(true)&&j.get("on").and_then(|v|v.as_bool())==Some(false)){
   if phase==2{ABORT.store(true,SeqCst);return true}
   if phase!=1||!HOME_OK.load(SeqCst){return false}
 }else if method!="robot.init"||phase!=0||!READY.load(SeqCst)||!OFF.load(SeqCst){return false}
 if p.edge!=0||!p.neutral(now)||p.dev!=dev{return false}
 p.edge=phase as u8+1;p.at=now;true
}
pub struct Trial{
 last_tick:Option<Instant>,stable:usize,phase:u8,start:u64,input:Pad,
 pub armed:bool,pub cut:bool,pub twist:[f64;3]
}
impl Trial{
 pub fn new()->std::io::Result<Self>{
   Ok(Self{last_tick:None,stable:0,phase:0,start:0,input:Pad::default(),armed:false,cut:false,twist:[0.;3]})
 }
 pub fn revoke(&mut self){
   ABORT.store(true,SeqCst);READY.store(false,SeqCst);HOME_OK.store(false,SeqCst);PHASE.store(9,SeqCst);
   if self.armed{self.cut=true}
   self.armed=false;ARMED.store(false,SeqCst);self.twist=[0.;3];
 }
 pub fn allowed(&self)->bool{
   let now=clock();
   self.armed&&!ABORT.load(SeqCst)&&self.input.alive(now)&&(self.phase==2||(self.phase==1&&now<self.start+HOME_TIMEOUT))
 }
 pub fn phase(&self)->u8{self.phase}
 pub fn initialized(&mut self){self.last_tick=Some(Instant::now());}
 pub fn tick(&mut self,tick:Instant,safe:bool,off:bool,home:bool)->u8{
   CYCLES.fetch_add(1,Relaxed);
   let timed=self.last_tick.replace(tick).is_none_or(|t|tick.saturating_duration_since(t)<=Duration::from_millis(36))
      &&tick.elapsed()<Duration::from_millis(20);
   let mut edge=0;
   if let Ok(mut p)=PAD.try_lock(){
      self.input=*p;edge=std::mem::take(&mut p.edge);
      if edge==1 {ARMED.store(true,SeqCst)}
   }
   let now=clock();
   if ABORT.load(SeqCst)||self.armed&&(!safe||!timed||!self.allowed()){
     if self.armed{REASON.store(if !safe{1}else if !timed{2}else if ABORT.load(SeqCst){4}else if !self.input.alive(now){3}else{5},SeqCst)}
     self.revoke();return 0
   }
   if !self.armed{
     self.stable=if safe&&off&&timed{self.stable.saturating_add(1)}else{0};
     READY.store(self.stable>=50,SeqCst);
   }
   HOME_OK.store(self.phase==1&&safe&&home&&now+100_000_000<self.start+HOME_TIMEOUT,SeqCst);
   self.twist=[0.;3];
   if edge>0{
     if edge!=self.phase+1||!self.input.neutral(now)||now.saturating_sub(self.input.at)>MOVE_NS||
         (edge==1&&self.stable<50)||(edge==2&&!HOME_OK.load(SeqCst)){REASON.store(6,SeqCst);self.revoke();return 0}
     if edge==1{self.start=now}
     self.phase=edge;self.armed=true;ARMED.store(true,SeqCst);READY.store(false,SeqCst);
     HOME_OK.store(false,SeqCst);PHASE.store(edge.into(),SeqCst);
   }
   if self.phase==2{
      self.twist=self.input.twist;
      if self.twist!=[0.;3]{SENT.fetch_add(1,Relaxed);}
   }
   edge
 }
}
pub fn checks()->bool{
 let mut p=Pad{stamp:10,centered:10,..Default::default()};
 if p.neutral(10)||!p.neutral(10+IDLE_NS)||p.alive(11+IDLE_NS){return false}
 p.twist=shape([0.32,-0.3,1.2]);
 if !bounded(p.twist)||p.alive(11+MOVE_NS)||!p.alive(10+MOVE_NS)||p.neutral(10+MOVE_NS)||
    bounded([f64::NAN,0.,0.])||!bounded(shape([-0.5,0.,0.])){return false}
 ["robot.init","robot.enable","robot.do","robot.loadPolicy","robot.move","robot.busCommand","robot.setSkill","robot.shutdown"].iter().all(|m|!public(m))&&clean()
}
