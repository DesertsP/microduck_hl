//! One supervised DualSense trial, no remote motion lease.
use super::proto;
use std::{sync::atomic::{AtomicBool,AtomicU64,Ordering::*},time::{Instant,Duration},path::Path};
pub static ABORT:AtomicBool=AtomicBool::new(false);
pub static CYCLES:AtomicU64=AtomicU64::new(0);
pub static READY:AtomicBool=AtomicBool::new(false);
pub static BENCH:AtomicBool=AtomicBool::new(false);
pub static PHASE:AtomicU64=AtomicU64::new(0);
pub static ARMED:AtomicBool=AtomicBool::new(false);
pub static WRITES:AtomicU64=AtomicU64::new(0);
pub static OFF:AtomicBool=AtomicBool::new(false);
pub static MAX_US:AtomicU64=AtomicU64::new(0);
pub const ROOT:&str="/opt/robot/mdzero69-q05";
fn clock()->u64{proto::clock::monotonic_ns()}
pub fn clean()->bool{std::fs::read_to_string("/proc/self/maps").is_ok_and(|s|!s.to_ascii_lowercase().contains("libonnxruntime"))}
pub fn public(method:&str)->bool{matches!(method,"hello"|"robot.mode"|"robot.health"|"robot.policies"|"robot.subscribe"|"robot.busStatus"|"robot.startupSubscribe"|"robot.safeToRestart"|"robot.status"|"robot.features"|"robot.info")}
pub fn status()->serde_json::Value{
 serde_json::json!({"build":"mdzero69-q05","fixture":BENCH.load(SeqCst),"cycles":CYCLES.load(SeqCst),
 "qualified":READY.load(SeqCst),"phase":PHASE.load(SeqCst),"armed":ARMED.load(SeqCst),"aborted":ABORT.load(SeqCst),
 "ort_absent":clean(),"allowed":"physical-pad-only","home_ok":HOME_OK.load(SeqCst),"input_frames":SENT.load(SeqCst),"cut_code":REASON.load(SeqCst),"guard_mask":GUARD_MASK.load(SeqCst),"walk_timer":false,
 "pad_alive":PAD.lock().unwrap().alive(clock()),"disabled":["roller_stand","handstand"],
 "walk_frames":WRITES.load(SeqCst),"max_walk_write_us":MAX_US.load(SeqCst),"confirmed_off":OFF.load(SeqCst)})
}
pub fn protected(path:&Path,dir:bool)->bool{
 use std::os::unix::fs::MetadataExt;
 std::fs::symlink_metadata(path).is_ok_and(|m|m.uid()==0&&m.mode()&0o022==0&&if dir{m.is_dir()}else{m.is_file()})
}
include!("pad.rs");
