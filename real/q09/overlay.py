"""Apply exact, checked edits to a private runtime69 copy. Never edit the checkout."""

import hashlib
import json
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent

work, bundle = map(Path, sys.argv[1:])
base = work.parent / "input/runtime69"
if not (work / ".private-md69-build").is_file() or work.resolve() == base.resolve():
    raise SystemExit("private build tree required")


def take(p):
    return p.read_text(encoding="utf8")


def put(p, txt):
    p.write_text(txt, encoding="utf8", newline="\n")


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def change(s, needle, rep):
    if s.count(needle) != 1:
        raise ValueError("runtime mismatch: " + needle)
    return s.replace(needle, rep)


def add(s, needle, rep):
    return change(s, needle, rep + "\n" + needle)


meta = json.loads(take(bundle / "export.json"))
for key, val in meta["files"].items():
    if sha(bundle / key) != val:
        raise ValueError("changed export " + key)
for key, val in json.loads(take(ROOT.parent / "runtime69/runtime-pins.json")).items():
    if hashlib.sha256(take(base / key).encode()).hexdigest() != val:
        raise ValueError("runtime drift " + key)
    put(work / key, take(base / key))
dc = work / "duck-control/src"
rd = work / "robotd/src"
slots = sorted(meta["slots"].values(), key=lambda x: x["id"])
pins = []
for i, a in enumerate(slots):
    f = bundle / a["file"]
    if i != a["id"] or sha(f) != a["sha256"] or f.stat().st_size != 8 * a["count"]:
        raise ValueError("slot mismatch")
    pins.append(
        '("{}",{},"{}",{})'.format(f.name, a["count"], a["sha256"], a["frames"])
    )
shutil.copyfile(bundle / "native_walk.c", dc / "native_walk.c")
put(
    dc / "native_walk.rs",
    change(take(ROOT / "native.rs"), "/* PINS */", ",\n".join(pins)),
)
policy = take(dc / "policy.rs")
start = policy.index("        if paths.stand.iter()")
end = policy.index("        // Everything below", start)
policy = (
    policy[:start]
    + """
        let selected=|p:&std::path::PathBuf|crate::native_walk::selected(p);
        if paths.stand.iter().chain(paths.sitstand.iter()).chain(paths.ground_pick.iter()).any(selected)
            || (paths.skills.iter().any(selected)&&!selected(&paths.walk))
            || (selected(&paths.walk) && paths.stand.is_some()) {
            return Err(PolicyError::Inference("invalid native slots: require native walk and stand=none".into()))
        }
"""
    + policy[end:]
)
policy = add(
    policy,
    "            policy.validate_loaded_contracts()?;",
    """
            if policy.md_info(Net::Walk).is_some_and(|(id,_,_,_)|id!=0)
               ||(0..policy.skills.len()).any(|j|policy.md_info(Net::Skill(j)).is_some_and(|v|v.0==0)) {
                return Err(PolicyError::Inference("wrong slot for native model".into()))
            }""",
)
policy = change(
    policy,
    "network.run(&Observation::zeroed(network.family))?;",
    "network.warm_native_or_onnx()?;",
)
policy = change(
    policy,
    "network.run(&Observation::zeroed(network.family)).map(drop)",
    "network.warm_native_or_onnx().map(drop)",
)
policy = add(
    policy,
    "    fn run(&mut self, observation: &Observation) -> Result<Action, PolicyError> {",
    """
    fn warm_native_or_onnx(&mut self)->Result<Action,PolicyError>{
        if let Backend::Native(n)=&mut self.backend{
            n.flags=31;
            let mut x=[0f32;61];x[5]= -1.;
            n.run(&Observation::from(x))
        }else{self.run(&Observation::zeroed(self.family))}
    }
""",
)
policy = change(
    policy,
    "        if changed {\n            network.reset();\n        }",
    """
        if changed {
            let flags=if let Backend::Native(n)=&network.backend{n.flags}else{0};
            network.reset();
            if let Backend::Native(n)=&mut network.backend{n.flags=flags;}
        }""",
)
policy = change(
    policy,
    "        if result.is_err() {\n            network.reset();",
    """
        if result.is_err() && !matches!(network.backend,Backend::Native(_)) {
            network.reset();""",
)
policy = change(
    policy,
    'Some("native-hd1910-0-0.01-2".to_string())',
    'Some(format!("md69-{}-{}",' + json.dumps(meta["id"]) + ",controller.kind))",
)
put(dc / "policy.rs", policy + "\n" + take(ROOT / "policy_impl.rs"))
ctrl = take(rd / "control.rs")
ctrl = change(
    ctrl, "pub struct Controller {", "pub struct Controller {\n    md_still: u16,"
)
ctrl = add(ctrl, "            last_net: None,", "            md_still: 0,")
ctrl = add(ctrl, "        self.last_net = None;", "        self.md_still=0;")
ctrl = add(
    ctrl,
    "        let (duration, chains, entry) = (def.duration, def.chain, def.entry_pose);",
    """
        if self.md_guarded(){return Err("native recovery in progress")}
        if let Some((_,frames,_,_))=self.policy.md_info(Net::Skill(index)){
            if self.md_still<50{return Err("wait for one second of quiet native walk")}
            if def.chain || def.unwind_s!=0. || (def.duration*50.-frames as f64).abs()>0.001 ||
               def.params.feetech_p.is_some() || def.command!=[0.;3] {
                return Err("invalid native episode")
            }
        }""",
)
ctrl = add(
    ctrl,
    "        let contract = self.policy.contract(net);",
    """
        if self.md_guarded() && net!=Net::Walk {
            return Err(PolicyError::Inference("native recovery interlock".into()))
        }
        let md=self.policy.md_info(net);
        let scale_mult=if md.is_some(){1.}else{scale_mult};
        if md.is_some() && (dt-0.02).abs()>1e-8 {
            return Err(PolicyError::Inference("native mode needs fixed 50 Hz and scale".into()))
        }""",
)
ctrl = add(
    ctrl,
    "        let runtime_scale = base_scale * scale_mult;",
    """
        let (base_scale,head_filter,legs_filter,gain)=match md{
            Some((2,_,_,_))=>(0.8,0.5,0.7,self.tuning.gain),
            Some(_)=>(1.,1.,1.,self.tuning.gain),
            None=>(base_scale,head_filter,legs_filter,gain)
        };""",
)
ctrl = change(
    ctrl,
    "            && active.remaining <= 0.0",
    "            && active.remaining <= if self.policy.md_info(Net::Skill(active.index)).is_some(){1e-8}else{0.0}",
)
ctrl = add(
    ctrl,
    "        self.last_net = Some(net);",
    """
        self.md_still=if net==Net::Walk && md.is_some() && !self.md_guarded() &&
            effective.twist_magnitude()<0.001 && sensors.imu.gravity[2]< -0.97 &&
            sensors.imu.gyro.iter().all(|v|v.abs()<0.4) {
            self.md_still.saturating_add(1)
        } else {0};""",
)
ctrl = change(
    ctrl,
    "            busy: self.busy(),",
    "            busy: self.busy() || self.md_guarded(),",
)
put(rd / "control.rs", ctrl + "\n" + take(ROOT / "control_impl.rs"))
main = take(rd / "main.rs")
main = change(main, "mod native_check;", "mod native_check;\nmod md_gate;")
main = add(
    main,
    "        match Policy::load(&paths, DEFAULT_STANDING_THRESHOLD) {",
    """
        if paths.walk.extension().is_some_and(|x|x=="mdwalk"){
            if policy_cfg.mode==params::Mode::Roller {
                return Err(PolicyError::Inference("unsupported native roller mode".into()))
            }
            for d in &policy_cfg.skills {
                if let Some(p)=d.resolved_path() && p.extension().is_some_and(|x|x=="mdskill") {
                    let name=p.file_stem().and_then(|x|x.to_str()).unwrap_or("");
                    if d.name!=format!("md_{name}") || d.chain || d.params.feetech_p.is_some() {
                        return Err(PolicyError::Inference("wrong native skill binding".into()))
                    }
                }
            }
        }""",
)
main = add(
    main,
    "    let mut was_driving = false;",
    "    let mut md_gate=md_gate::Gate::new();",
)
main = add(
    main,
    "        let driving = snapshot.enabled\n            && bringup == Bringup::Ready",
    """
        let md_active=controller.as_ref().is_some_and(Controller::md_native);
        if !snapshot.enabled { md_gate.stop(); }
        if md_active && snapshot.enabled && was_driving && (!imu_warm || fresh.is_none()) {
            md_gate.locked=true;
        }
        let mut md_skip=md_active && snapshot.enabled && md_gate.locked;
        let mut md_wrote=false;""",
)
main = add(
    main,
    "            (true, Some(sensors)) => {",
    """
            (true, _) if md_skip => (hold,policy_cfg.gain,false,"md_locked".into()),""",
)
main = add(
    main,
    "                match controller.step(sensors, &adapted, snapshot.pose.active, dt, scale_mult) {",
    """
                if md_active {
                    let valid=feetech && fresh.is_some() && imu_warm && safety.feetech_control_status()
                        .is_some_and(|s|s.imu_ready && s.imu_mount_verified && s.all_joints_fresh &&
                            !s.joints_held && s.torque_state_confirmed==Some(true));
                    let phase=controller.md_state().map_or(0,|v|v.3);
                    let flags=md_gate.flags(tick_start,phase,valid);
                    controller.md_prepare(flags);
                }""",
)
main = add(
    main,
    "                        policy_mouth = step.drives_mouth;",
    """
                        if md_active {
                            let phase=controller.md_state().map_or(0,|v|v.3);
                            if md_gate.recovering && phase==0 {md_gate.locked=true;md_skip=true;}
                            md_gate.recovering=phase!=0;
                            md_gate.waiting=false;
                            md_wrote=controller.md_state().is_some();
                        }""",
)
main = add(
    main,
    '                        tracing::warn!(error = %e, "inference failed; holding");',
    """
                        if md_active {
                            md_skip=true;
                            let wait=controller.md_state().is_some_and(|(_,_,s,p)|s==1 && p==1);
                            if !wait {md_gate.locked=true;}
                            if !md_gate.waiting || !wait {tracing::warn!(wait,"native no-write");}
                            md_gate.waiting=wait;
                            md_gate.recovering=true;
                        }else""",
)
main = change(
    main,
    '}else\n                        tracing::warn!(error = %e, "inference failed; holding");',
    '}else{tracing::warn!(error = %e, "inference failed; holding");}',
)
main = change(
    main,
    "        if startup_pose_ready {\n            last_targets = targets;",
    """
        if md_wrote && tick_start.elapsed() >= Duration::from_millis(20) {
            md_skip=true;
            md_gate.locked=true;
            tracing::error!("native write deadline missed");
        }
        if startup_pose_ready && !(md_skip && !in_limp_fall && !powered_off && shutdown_rest.is_none()) {
            last_targets = targets;""",
)
main = change(
    main,
    '                Err(e) => tracing::warn!(error = %e, "bus write failed"),',
    """
                Err(e) => {
                    if md_active && driving {md_gate.locked=true;}
                    tracing::warn!(error = %e, "bus write failed")
                },""",
)
main = add(
    main,
    "    if let Some(Command::CheckWalk { path, vectors }) = &args.command {",
    '''
    if !matches!(&args.command,Some(Command::CheckWalk{..})|Some(Command::DeploymentInfo))
        && std::env::var("MD_ACTIVATE").as_deref()!=Ok("'''
    + meta["id"]
    + """") {
        eprintln!("no service activation, use check-walk for offline validation");
        return ExitCode::FAILURE;
    }""",
)
put(rd / "main.rs", main)
put(
    rd / "md_gate.rs",
    "use super::proto;\n" + take(ROOT / "gate.rs").replace("//!", "//"),
)
check = take(base / "robotd/src/native_check.rs").split("pub(super) fn check(")[0]
check = add(
    check,
    "        let step = ctrl.step(&sensors, &cmd, false, 0.020, 1.)?;",
    "        ctrl.md_prepare(31);",
)
check += (
    take(ROOT / "check.rs")
    .replace("/* ROWS */", str(meta["reference"]["frames"]))
    .replace("/* FILES */", ",".join(json.dumps(a["file"]) for a in slots))
)
put(rd / "native_check.rs", check)
subprocess.run(
    [
        "rustfmt",
        "--edition",
        "2024",
        str(rd / "native_check.rs"),
        str(rd / "md_gate.rs"),
        str(dc / "native_walk.rs"),
    ],
    check=True,
)
