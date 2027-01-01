//! Read-only instrumentation for the stock control.69 power and input loop.
use super::proto;
use std::{sync::atomic::{AtomicBool,AtomicU64,Ordering::*},path::Path};

pub static CYCLES:AtomicU64=AtomicU64::new(0);
pub static READY:AtomicBool=AtomicBool::new(false);
pub static BENCH:AtomicBool=AtomicBool::new(false);
pub static PHASE:AtomicU64=AtomicU64::new(0);
pub static ARMED:AtomicBool=AtomicBool::new(false);
pub static WRITES:AtomicU64=AtomicU64::new(0);
pub static OFF:AtomicBool=AtomicBool::new(false);
pub static MAX_US:AtomicU64=AtomicU64::new(0);
pub const ROOT:&str="/opt/robot/mdzero69-q09";
fn clock()->u64{proto::clock::monotonic_ns()}
pub fn clean()->bool{std::fs::read_to_string("/proc/self/maps").is_ok_and(|s|!s.to_ascii_lowercase().contains("libonnxruntime"))}
pub fn public(method:&str)->bool{matches!(method,"hello"|"robot.skills"|"robot.mode"|"robot.health"|"robot.policies"|"robot.subscribe"|"robot.busStatus"|"robot.startupSubscribe"|"robot.safeToRestart"|"robot.status"|"robot.features"|"robot.info")}
pub fn protected(path:&Path,dir:bool)->bool{
 use std::os::unix::fs::MetadataExt;
 std::fs::symlink_metadata(path).is_ok_and(|m|m.uid()==0&&m.mode()&0o022==0&&if dir{m.is_dir()}else{m.is_file()})
}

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

pub static INPUT:AtomicU64=AtomicU64::new(0);
pub static LAST_PAD:AtomicU64=AtomicU64::new(0);
pub static HOME:AtomicBool=AtomicBool::new(false);
pub static GAPS:AtomicU64=AtomicU64::new(0);
pub static SKIPPED:AtomicU64=AtomicU64::new(0);
pub static PEAK:AtomicU64=AtomicU64::new(0);
pub fn pad_seen(){LAST_PAD.store(clock(),Relaxed)}
pub fn checks()->bool{clean()}
pub fn status()->serde_json::Value{
 let last=LAST_PAD.load(Relaxed);
 serde_json::json!({"build":"mdzero69-q09","fixture":BENCH.load(Relaxed),"cycles":CYCLES.load(Relaxed),
 "qualified":READY.load(Relaxed),"phase":PHASE.load(Relaxed),"armed":ARMED.load(Relaxed),
 "ort_absent":clean(),"allowed":"control.69-actions","actions":super::action::report(),"home_ok":HOME.load(Relaxed),"input_frames":INPUT.load(Relaxed),
 "walk_timer":false,"held_ticks":GAPS.load(Relaxed),"longest_gap":PEAK.load(Relaxed),"native_no_write":SKIPPED.load(Relaxed),
 "pad_alive":last!=0&&clock().saturating_sub(last)<300000000,"disabled":["roller_stand","handstand"],
 "walk_frames":WRITES.load(Relaxed),"max_walk_write_us":MAX_US.load(Relaxed),"confirmed_off":OFF.load(Relaxed)})
}
