//! Nonblocking, opt-in local interlock. A token cannot pre-arm the next fall.
use std::time::{Duration,Instant};
use std::os::unix::net::UnixDatagram;

pub(crate) struct Gate {
    socket:Option<UnixDatagram>, since:Option<u64>, last:u64, last_tick:Option<Instant>,
    pub locked:bool, pub waiting:bool, pub recovering:bool,
}
impl Gate{
    pub fn new()->Self{
        let socket=if std::env::var_os("MD_RISE").as_deref()==Some(std::ffi::OsStr::new("1")){
            UnixDatagram::bind("/run/md-native/clear.sock").and_then(|s|{s.set_nonblocking(true)?;Ok(s)}).map_err(|e|{
                tracing::error!(%e,"rise interlock unavailable, disabled")
            }).ok()
        }else{None};
        Self{socket,since:None,last:0,last_tick:None,locked:false,waiting:false,recovering:false}
    }
    pub fn permit(&mut self,phase:i32)->i32{
        if phase==0 || phase==7 {self.since=None;self.last=0;return 0}
        let now=proto::clock::monotonic_ns();
        let start=*self.since.get_or_insert(now);
        if let Some(s)=&self.socket{
            let mut b=[0u8;18];
            for _ in 0..16{
                if let Ok(n)=s.recv(&mut b) {
                    self.last=lease(&b[..n],start,now);
                }else{break}
            }
        }
        if self.last>0 && now.saturating_sub(self.last)<=80_000_000 {96}else{0}
    }
    pub fn flags(&mut self,tick:Instant,phase:i32,valid:bool)->i32{
        let timely=self.last_tick.replace(tick).is_none_or(|last|tick.saturating_duration_since(last)<=Duration::from_millis(36));
        let mut bits=self.permit(phase);
        if valid{bits|=7}
        if !self.locked{bits|=8}
        if timely && tick.elapsed() < Duration::from_millis(20){bits|=16}
        bits
    }
    pub fn stop(&mut self){
        self.since=None;self.last=0;self.last_tick=None;
        self.waiting=false;self.recovering=false;
        // A latched fault requires a service restart while unloaded.
    }
}

fn lease(msg:&[u8],start:u64,now:u64)->u64{
    if msg.len()!=17 || msg[16]!=3 {return 0}
    let issued=u64::from_le_bytes(msg[0..8].try_into().unwrap());
    let stamp=u64::from_le_bytes(msg[8..16].try_into().unwrap());
    if issued>=start && issued<=stamp && stamp<=now && now-stamp<=80_000_000
        && now-issued<=11_000_000_000 {stamp}else{0}
}
pub fn self_check()->bool{
    let mut msg=[0u8;17];
    msg[..8].copy_from_slice(&100u64.to_le_bytes());
    msg[8..16].copy_from_slice(&200u64.to_le_bytes());msg[16]=3;
    if lease(&msg,99,210)!=200 || lease(&msg,101,210)!=0 ||
        lease(&msg,99,80_000_201)!=0 || lease(&msg,99,199)!=0 ||
        lease(&msg[..10],99,210)!=0 {return false}
    msg[16]=0;
    lease(&msg,99,210)==0
}
