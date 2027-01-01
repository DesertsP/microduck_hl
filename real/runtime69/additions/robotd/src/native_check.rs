//! This subcommand returns before any bus, daemon lock, IPC or service startup.
use super::*;
use duck_control::{Observation, Sensors, policy::Net};
use serde_json::{Value, json};
type ResultE<T> = Result<T, Box<dyn std::error::Error>>;

fn load(path: &Path) -> ResultE<Policy> {
    Ok(Policy::load(
        &PolicyPaths {
            walk: path.into(),
            ..Default::default()
        },
        DEFAULT_STANDING_THRESHOLD,
    )?)
}

fn series(ctrl: &mut Controller, home: [f64; 15]) -> ResultE<Vec<[f64; 15]>> {
    let mut out = Vec::new();
    ctrl.reset();
    let mut sensors = Sensors {
        positions: home,
        ..Default::default()
    };
    sensors.imu.gravity = [0., 0., -1.];
    for tick in 0..160 {
        let cmd = PolicyCommand {
            twist: [if (50..100).contains(&tick) { 0.16 } else { 0. }, 0., 0.],
            ..Default::default()
        };
        let step = ctrl.step(&sensors, &cmd, false, 0.020, 1.)?;
        if step.drives_mouth
            || step.label.as_ref() != "walk"
            || !step.targets.iter().all(|x| x.is_finite())
        {
            return Err("unexpected controller mapping".into());
        }
        out.push(step.targets);
    }
    Ok(out)
}

fn roundtrip(config: &Path, path: &Path, home: [f64; 15]) -> ResultE<Value> {
    let mut setup = params::Params::load(config, true)?;
    selftrained_profile::configure(&mut setup, false)?;
    if setup.bus.protocol != params::BusProtocol::Feetech || setup.control.hz != 50 {
        return Err("requires Feetech at 50 Hz".into());
    }
    let original = setup.policy.walk.clone().ok_or("missing original slot")?;
    if original.extension().and_then(|x| x.to_str()) != Some("onnx") {
        return Err("expect an ONNX baseline".into());
    }
    let mut context = selftrained_profile::Context::new(false);
    let mut result = Vec::new();
    let mut first = None;
    for choice in [original.as_path(), path, original.as_path()] {
        let mut candidate = setup.policy.clone();
        candidate.walk = Some(choice.to_owned());
        selftrained_profile::validate_policy(&candidate, 50)?;
        let cfg = candidate.resolved();
        let policy = load(choice)?;
        let gain = context.accept(&policy, &cfg)?;
        let mut ctrl =
            try_controller_for(&cfg, setup.safety.limp_fall, None)?.ok_or("disabled controller")?;
        let steps = series(&mut ctrl, home)?;
        let m = ctrl.active_model().ok_or("no active model")?;
        if m.path != choice {
            return Err("unexpected fallback".into());
        }
        if choice == original {
            if let Some(before) = &first {
                if before != &steps {
                    return Err("ONNX mapping changed after restore".into());
                }
            } else {
                first = Some(steps);
            }
        }
        result.push(json!({"sha256":m.sha256,"slot":m.path,"scale":ctrl.applied_action_scale(),"filters":ctrl.active_target_filters(),"firmware_p":gain}));
    }
    Ok(json!(result))
}

pub(super) fn check(path: &Path, vectors: &Path, config: Option<&Path>) -> ResultE<Value> {
    if path.extension().and_then(|s| s.to_str()) != Some("mdwalk") {
        return Err("expected .mdwalk".into());
    }
    let mut policy = load(path)?;
    let walk = policy.contract(Net::Walk).ok_or("missing walk contract")?;
    let home = walk.home;
    let gain = walk.firmware_p;
    let bytes = std::fs::read(vectors)?;
    if bytes.len() != 700 * 75 * 8 {
        return Err("wrong vector count".into());
    }
    let mut max_delta = 0_f64;
    for (i, row) in bytes.chunks_exact(75 * 8).enumerate() {
        if i % 350 == 0 {
            policy.reset();
        }
        let frame: [f64; 75] = std::array::from_fn(|k| {
            f64::from_le_bytes(row[k * 8..(k + 1) * 8].try_into().unwrap())
        });
        if !frame.iter().all(|x| x.is_finite()) {
            return Err("bad test vector".into());
        }
        let obs: [f32; 61] = std::array::from_fn(|k| frame[k] as f32);
        let y = policy.infer(&Observation::from(obs), Net::Walk)?;
        for (v, w) in y.as_slice().iter().zip(&frame[61..]) {
            max_delta = max_delta.max((*v as f64 - *w).abs());
        }
    }
    if max_delta > 1e-5 {
        return Err(format!("replay mismatch {max_delta}").into());
    }
    let invalid = Observation::from([f32::NAN; 61]);
    if policy.infer(&invalid, Net::Walk).is_ok() {
        return Err("invalid observation accepted".into());
    }
    let mut ctrl = Controller::new(
        policy,
        Tuning {
            gain: u16::from(gain),
            action_scale: 0.7,
            ..Default::default()
        },
        SkillTuning::default(),
    );
    let a = series(&mut ctrl, home)?;
    if ctrl.active_target_filters() != (1., 1.)
        || ctrl.applied_action_scale() != Some(1.)
        || a != series(&mut ctrl, home)?
    {
        return Err("action mapping or episode reset".into());
    }
    let restored = config.map(|cfg| roundtrip(cfg, path, home)).transpose()?;
    Ok(
        json!({"bus_opened":false,"vectors":700,"max_delta":max_delta,"reset_equal":true,
        "nan_rejected":true,"synthetic_steps":160,"offline_slot_sequence":restored}),
    )
}
