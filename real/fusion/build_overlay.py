"""Generate a private Fusion m02/m03 control.69 overlay from a verified Q12 source tree.

100% Python stdlib + ``policies/`` (zero dependency on ``sim/``, NumPy, or MuJoCo).
Combines ``policies/fusion_v1/`` with ``policies/supervisor/`` via clean C11 preprocessor
switches and parameterized CLI paths (no hardcoded personal cache paths).
"""

from __future__ import annotations

import argparse
import hashlib
import re
import shutil
from pathlib import Path

from policies.supervisor.compose import SUPERVISOR_DIR, compose_supervisor_overlay
from policies.verify import verify_fusion_freeze, verify_g37_gains

Q12_ROBOTD_SHA256 = "3b9e8f75bd7419124894209b74345b987f000772a19af5f5f96795c7bd78c2ab"


def _digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _patch_from(
    base_src: Path,
    out_src: Path,
    version: str,
    name: str,
    *pairs: tuple[str, str],
) -> None:
    data = (base_src / name).read_text(encoding="utf-8").replace("mdzero69-q12", "md" + version)
    for old, new in pairs:
        if data.count(old) != 1:
            raise ValueError(f"Expected unique patch anchor in {name}: {old[:60]!r}")
        data = data.replace(old, new)
    (out_src / name).write_text(data, encoding="utf-8", newline="\n")


def _extend(out_src: Path, name: str, before: str, after: str) -> None:
    path = out_src / name
    text = path.read_text(encoding="utf-8")
    if text.count(before) != 1:
        raise ValueError(f"Expected unique extend anchor in {name}: {before[:60]!r}")
    path.write_text(text.replace(before, after), encoding="utf-8", newline="\n")


def build_fusion_overlay(
    *,
    q12_base: Path,
    out_dir: Path,
    variant: str = "m03",
    fixture_source: Path | None = None,
    verify_q12_binary: bool = True,
) -> Path:
    """Stage a self-contained Fusion m02/m03 Rust+C source tree under ``out_dir``."""
    if variant not in ("m02", "m03"):
        raise ValueError(f"Unsupported Fusion variant: {variant}")
    m03 = variant == "m03"
    version = f"fusion-{variant}"

    if verify_q12_binary:
        robotd_bin = q12_base / "out/aarch64-unknown-linux-gnu/release/robotd"
        if _digest(robotd_bin) != Q12_ROBOTD_SHA256:
            raise ValueError(f"Q12 reference binary SHA-256 mismatch: {robotd_bin}")

    out_src = out_dir / "src"
    if not out_src.exists():
        for sub in ("src", "test"):
            shutil.copytree(q12_base / sub, out_dir / sub)

    walk, sit, _ = verify_fusion_freeze()
    gains = verify_g37_gains()

    bridge = (
        '\n_Static_assert(sizeof(ManualSession)<=4200*sizeof(double),"session");\n'
        "void fm_init(void){ const double values[12]={"
        + ",".join(map(str, gains))
        + "}; tune(values); }\n"
        "int fm_walk(const double*p,double*s,const double*o,double*u,int flags,void*ctx,const long long*t){\n"
        "    Pad a={t[0],t[1],t[2],(int)t[3],(int)t[4],0,0,{0,0,0}};\n"
        "    a.twist[0]=clip1(o[48],.30);a.twist[1]=clip1(o[49],.18);a.twist[2]=clip1(o[50],1.30);\n"
        "    ManualSession *session=ctx;\n"
        "    if(s[MD_S_GUARD_PHASE]==FALLEN && !session->pad.owner && a.authorized){\n"
        "        session->pad.owner=a.owner;\n"
        "    }\n"
        "    return manual_step(ctx,p,s,o,u,&a,flags,0,0,NULL,NULL);\n"
        "}\n"
    )

    cdir = out_src / "duck-control" / "src"
    sup_inc = cdir / "supervisor"
    sup_inc.mkdir(parents=True, exist_ok=True)
    for header in sorted(SUPERVISOR_DIR.glob("*.h")):
        shutil.copy2(header, sup_inc / header.name)
    supervisor_code = compose_supervisor_overlay(enable_rise_damping=m03, supervised_lease=True)
    (cdir / "native_walk.c").write_bytes(
        walk + b"\n" + supervisor_code.encode("utf-8") + bridge.encode("utf-8")
    )
    sit_text = sit.decode("utf-8")
    symbols = set(re.findall(r"API (?:void|int) (\w+)\(", sit_text))
    (cdir / "fusion_seat.c").write_text(
        "".join(f"#define {sym} seat_{sym}\n" for sym in sorted(symbols)) + sit_text,
        encoding="utf-8",
        newline="\n",
    )

    base_src = q12_base / "src"
    _patch_from(
        base_src,
        out_src,
        version,
        "duck-control/build.rs",
        (
            '    let obj = out.join("walk.o");',
            '    println!("cargo:rerun-if-changed=src/fusion_seat.c");\n'
            '    let seat=out.join("seat.o");\n'
            '    assert!(Command::new(tool("CC","cc")).args(["-std=c11","-O2","-ffp-contract=off",\n'
            '    "-fPIC","-fvisibility=hidden","-I","src","-c","src/fusion_seat.c","-o"]).arg(&seat).status().unwrap().success());\n'
            '    let obj = out.join("walk.o");',
        ),
        (
            '                "-Dcontrol=md_walk_step",',
            '                "-I",\n                "src",\n                "-Dcontrol=md_walk_step",',
        ),
        ("            .arg(obj)", "            .arg(obj).arg(seat)"),
    )
    _patch_from(
        base_src,
        out_src,
        version,
        "duck-control/src/lib.rs",
        ("mod native_walk;", "mod native_walk;\npub use native_walk::fusion_packet;"),
    )
    _patch_from(
        base_src,
        out_src,
        version,
        "duck-control/src/native_walk.rs",
        (
            'unsafe extern "C" {',
            "thread_local!{static INPUT:std::cell::Cell<[i64;5]>=const{std::cell::Cell::new([0;5])};}\n"
            "pub fn fusion_packet(v:[i64;5]){INPUT.set(v);}\n"
            "static INIT:std::sync::Once=std::sync::Once::new();\n"
            'unsafe extern "C" {\n'
            "    fn fm_init();\n"
            "    fn seat_brake_transfer(from:*const f64,to:*mut f64)->i32;\n"
            "    fn seat_duck_action(p:*const f64,s:*mut f64,o:*const f64,u:*mut f64,flags:i32,slot:i32)->i32;\n"
            "    fn fm_walk(p:*const f64,s:*mut f64,o:*const f64,u:*mut f64,flags:i32,ctx:*mut f64,t:*const i64)->i32;",
        ),
        (
            "    fn duck_step(p: *const f64, s: *mut f64, o: *const f64, u: *mut f64, flags: i32) -> i32;",
            "",
        ),
        (
            "    state: Box<[f64; 4096]>,",
            "    state: Box<[f64; 4096]>,\n    session: Box<[f64;4200]>,",
        ),
        (
            "        let fail = |s: &str|",
            "        INIT.call_once(||unsafe {fm_init()});\n        let fail = |s: &str|",
        ),
        (
            "                state: Box::new([0.; 4096]),",
            "                state: Box::new([0.; 4096]),session: Box::new([0.;4200]),",
        ),
        ("self.state.fill(0.);", "self.state.fill(0.);self.session.fill(0.);"),
        (
            "self.state.copy_from_slice(&*src.state);",
            "self.state.copy_from_slice(&*src.state);self.session.copy_from_slice(&*src.session);",
        ),
        (
            "    pub fn frames(&self)",
            "    pub fn begin_external_fall(&mut self) {\n"
            "        self.reset();\n"
            "        self.state[0]=1.; // FALLEN\n"
            "        self.state[3600]=1.; // DOWN_R\n"
            "    }\n"
            "    pub fn handover(&mut self,seat:&Self,obs:&Observation)->Result<(),PolicyError>{\n"
            "        if seat.kind!=1 || self.kind!=0 || seat.state[902]<0.5 || seat.status!=0 ||\n"
            "          unsafe{seat_brake_transfer(seat.state.as_ptr(),self.state.as_mut_ptr())}!=1 {\n"
            '           self.status=2;return Err(PolicyError::Inference("Fusion brake handover refused".into()))\n'
            "        }\n"
            "        self.state[3200]=1.;\n"
            "        for i in 0..14{self.state[3208+i]=obs.as_slice()[34+i] as f64;}\n"
            "        Ok(())\n"
            "    }\n"
            "    pub fn frames(&self)",
        ),
        ("                duck_step(", "                fm_walk("),
        (
            "                    flags,\n                )\n            } else {",
            "                    flags,self.session.as_mut_ptr(),INPUT.get().as_ptr(),\n"
            "                )\n"
            "            } else if self.kind==1 {\n"
            "                seat_duck_action(self.params.as_ptr(),self.state.as_mut_ptr(),x.as_ptr(),y.as_mut_ptr(),flags,1)\n"
            "            } else {",
        ),
    )
    _patch_from(
        base_src,
        out_src,
        version,
        "duck-control/src/policy.rs",
        (
            "        let network = match net {\n            Net::Walk => &mut self.walk,",
            "        let returning=net==Net::Walk && self.active==Some(Net::SitStand);\n"
            "        if returning {\n"
            "            if let (Backend::Native(w),Some(Backend::Native(s)))=(&mut self.walk.backend,self.sitstand.as_ref().map(|x|&x.backend)){\n"
            "                w.handover(s,obs)?;\n"
            "            }\n"
            "        }\n"
            "        let network = match net {\n            Net::Walk => &mut self.walk,",
        ),
    )
    _extend(
        out_src,
        "duck-control/src/policy.rs",
        " pub fn field_grant(&mut self,health:i32){",
        " pub fn begin_external_fall(&mut self){\n"
        "    if let Backend::Native(n)=&mut self.walk.backend {\n"
        "        n.begin_external_fall();\n"
        "        self.active=Some(Net::Walk);\n"
        "    }\n"
        " }\n"
        " pub fn field_grant(&mut self,health:i32){",
    )
    _patch_from(base_src, out_src, version, "robotd/src/control.rs")
    _extend(
        out_src,
        "robotd/src/control.rs",
        " pub fn field_reason(&self)",
        " pub fn begin_external_fall(&mut self,pose:&[f64;NUM_JOINTS]){\n"
        "    self.forget();\n"
        "    self.seed_from_pose(pose);\n"
        "    self.policy.begin_external_fall();\n"
        " }\n"
        " pub fn field_reason(&self)",
    )
    _patch_from(
        base_src,
        out_src,
        version,
        "robotd/src/intents.rs",
        ("    pub twist_age: Duration,", "    pub twist_age: Duration,\n    pub fusion_at_us:u64,"),
        (
            "            twist_age: Duration::from_micros(now.saturating_sub(twist.at_us)),",
            "            fusion_at_us:twist.at_us,\n"
            "            twist_age: Duration::from_micros(now.saturating_sub(twist.at_us)),",
        ),
        (
            "    pub fn request_init(&self) {",
            "    pub fn activate_fusion_recovery(&self,generation:u64,enabled:bool)->bool{\n"
            "        let expected=(generation<<1)|u64::from(enabled);\n"
            "        let next=if enabled{expected}else{expected.wrapping_add(3)};\n"
            "        self.enabled.compare_exchange(expected,next,Ordering::Relaxed,Ordering::Relaxed).is_ok()\n"
            "    }\n\n"
            "    pub fn request_init(&self) {",
        ),
    )
    _patch_from(
        base_src,
        out_src,
        version,
        "robotd/src/trial.rs",
        ('"control.69-actions"', '"fusion-manual-actions"'),
    )
    _patch_from(
        base_src,
        out_src,
        version,
        "robotd/src/rise.rs",
        (
            " pub fn active(&self)->bool{self.event!=0}",
            " pub fn active(&self)->bool{self.event!=0}\n"
            " pub fn begin_external(&mut self,ms:u64)->bool {\n"
            "    if !self.enabled || self.failed || self.active(){return false}\n"
            "    let (dev,generation)=action::session();\n"
            "    let now=proto::clock::monotonic_ns();\n"
            "    if dev==0 || now.saturating_sub(trial::LAST_PAD.load(Acquire))>ms.saturating_mul(1_000_000){return false}\n"
            "    let present=if trial::BENCH.load(Acquire){\n"
            '        std::path::Path::new("fixture-pad").is_file()\n'
            "    }else{\n"
            "        use std::os::unix::fs::MetadataExt;\n"
            '        std::fs::metadata("/dev/input/js0").is_ok_and(|m|m.ino()==dev)\n'
            '            && !std::path::Path::new("/dev/input/js1").exists()\n'
            "    };\n"
            "    if !present{return false}\n"
            "    self.observed=true; self.event=now; self.device=dev; self.generation=generation;\n"
            "    self.gap=Gap{last_good:now,..Gap::default()};\n"
            "    REASON.store(0,Relaxed); DIRECTION.store(0,Relaxed); self.phase(1);\n"
            "    true\n"
            " }",
        ),
    )
    _patch_from(
        base_src,
        out_src,
        version,
        "robotd/src/main.rs",
        (
            "                    controller.md_manual(flags,slot);",
            "                    let (owner,_)=action::session();\n"
            "                    let stamp=snapshot.fusion_at_us;\n"
            "                    let age=snapshot.twist_age.as_micros() as u64;\n"
            "                    let live=owner!=0 && age < params.safety.deadman_ms.min(100)*1000 && stamp!=0;\n"
            "                    duck_control::fusion_packet([((stamp+age)/1000) as i64,(stamp/1000) as i64,stamp as i64,\n"
            "                        ((owner%2147483646)+1) as i64,live as i64]);\n"
            "                    controller.md_manual(flags,slot);",
        ),
    )

    if (q12_base / "build.sh").is_file():
        (out_dir / "build.sh").write_text(
            (q12_base / "build.sh")
            .read_text(encoding="utf-8")
            .replace("q12-expressions", version)
            .replace("mdzero69-q12", "md" + version)
            .replace("-j1", "-j4")
            .replace("for mode in host arm", "for mode in arm host"),
            encoding="utf-8",
            newline="\n",
        )
    if fixture_source is not None and fixture_source.is_file():
        (out_dir / "fixture.py").write_text(
            fixture_source.read_text(encoding="utf-8").replace("mdzero69-q12", "md" + version),
            encoding="utf-8",
            newline="\n",
        )
    return out_dir


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--base", type=Path, required=True, help="Verified local Q12 source base directory"
    )
    parser.add_argument("--out", type=Path, required=True, help="Output directory outside repo")
    parser.add_argument("--variant", choices=("m02", "m03"), default="m03")
    parser.add_argument("--fixture", type=Path, help="Optional local fixture12.py template")
    parser.add_argument("--skip-binary-check", action="store_true")
    args = parser.parse_args()
    dest = build_fusion_overlay(
        q12_base=args.base.resolve(),
        out_dir=args.out.resolve(),
        variant=args.variant,
        fixture_source=args.fixture.resolve() if args.fixture else None,
        verify_q12_binary=not args.skip_binary_check,
    )
    print(f"Generated Fusion {args.variant} overlay -> {dest}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
