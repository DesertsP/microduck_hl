pub(super) fn check(path:&Path,vectors:&Path,config:Option<&Path>)->ResultE<Value>{
    use std::time::Instant;
    const ROWS:usize=/* ROWS */;
    const FILES:[&str;9]=[/* FILES */];
    if !md_gate::self_check(){return Err("lease check".into())}
    let paths=PolicyPaths{walk:path.into(),skills:FILES[1..].iter().map(|f|path.with_file_name(f)).collect(),..Default::default()};
    let make=||Policy::load(&paths,DEFAULT_STANDING_THRESHOLD);
    let mut direct=make()?;
    let policy=make()?;
    let c=direct.contract(Net::Walk).ok_or("missing contract")?;
    let home=c.home;
    let gain=c.firmware_p;
    let mut skills=SkillTuning::default();
    for (i,name) in FILES.iter().skip(1).enumerate(){
        let (id,n,_,_)=direct.md_info(Net::Skill(i)).ok_or("expected native")?;
        if id!=i+1{return Err("id mismatch".into())}
        skills.skills.push(params::SkillDef{
            name:format!("md_{}",name.split('.').next().unwrap()),path:Some(path.with_file_name(name)),duration:n as f64/50.,
            chain:false,unwind_s:0.,entry_pose:params::EntryPose::Standing,command:[0.;3],unwind:[0.;3],params:Default::default()
        });
    }
    let mut ctrl=Controller::new(policy,Tuning{gain:gain.into(),..Default::default()},skills);
    let bytes=std::fs::read(vectors)?;
    if bytes.len()!=ROWS*91*8{return Err("wrong vector length".into())}
    let mut raw=0f64;
    let mut target=0f64;
    let mut ns=Vec::with_capacity(ROWS);
    let mut counts=[0usize;9];
    let mut label=0usize;
    for (j,row) in bytes.chunks_exact(91*8).enumerate(){
        let v:[f64;91]=std::array::from_fn(|i|f64::from_le_bytes(row[8*i..8*i+8].try_into().unwrap()));
        if !v.iter().all(|x|x.is_finite()) || !(0.0..=8.).contains(&v[0]) || v[0].fract()!=0. || ![0.,1.].contains(&v[1]){return Err("malformed replay".into())}
        if v[1]==1. {
            label=v[0] as usize;
            direct.reset();
            ctrl.reset_for_home();
            if label!=0 {
                if ctrl.start_skill(label-1).is_ok(){return Err("cold skill accepted".into())}
                let mut quiet=Sensors{positions:home,..Default::default()};
                quiet.imu.gravity=[0.,0.,-1.];
                for _ in 0..50 {
                    ctrl.md_prepare(31);
                    ctrl.step(&quiet,&PolicyCommand::default(),false,0.020,1.11)?;
                }
                if ctrl.start_skill(label-1)!=Ok(true){return Err("skill not started".into())}
                // Replay cold coefficient vectors after admission. Also test the warm handoff below.
                ctrl.reset();
            }
        }
        if label!=v[0] as usize {return Err("unmarked switch".into())}
        counts[label]+=1;
        let net=if label==0{Net::Walk}else{Net::Skill(label-1)};
        let x:[f32;61]=std::array::from_fn(|i|v[i+2] as f32);
        direct.md_prepare(31);
        let y=direct.infer(&Observation::from(x),net)?;
        let mut s=Sensors{positions:home,..Default::default()};
        s.imu.gyro.copy_from_slice(&v[2..5]);
        s.imu.gravity.copy_from_slice(&v[5..8]);
        for k in 0..14 {
            let l=if k<9{k}else{k+1};
            s.positions[l]+=v[k+8];
            s.velocities[l]=v[k+22];
            raw=raw.max((y.as_slice()[k] as f64-v[63+k]).abs());
        }
        let cmd=PolicyCommand{twist:[v[50],v[51],v[52]],..Default::default()};
        ctrl.md_prepare(31);
        let start=Instant::now();
        let step=ctrl.step(&s,&cmd,false,0.02,1.12)?;
        ns.push(start.elapsed().as_nanos() as u64);
        if step.drives_mouth || step.gain!=5 || !step.targets.iter().all(|v|v.is_finite()) ||
            ctrl.md_state().map(|v|v.0)!=Some(label) {return Err("controller mapping".into())}
        for k in 0..14{
            let l=if k<9{k}else{k+1};
            target=target.max((step.targets[l]-v[77+k]).abs());
        }
        if raw>1e-5 || target>1e-5 {return Err(format!("row {j} slot {label} raw={raw} mapped={target}").into())}
    }
    if counts.contains(&0){return Err("missing action replay".into())}
    let mut x=[0f32;61];x[5]= -1.;
    for flags in [30,29,27,23,15]{
        direct.reset();
        direct.md_prepare(flags);
        if direct.infer(&Observation::from(x),Net::Walk).is_ok(){return Err("invalid flags".into())}
        direct.md_prepare(31);
        if direct.infer(&Observation::from(x),Net::Walk).is_ok(){return Err("lock not latched".into())}
    }
    direct.reset();
    x[5]=0.;x[3]= -1.;
    for tick in 0..33 {
        direct.md_prepare(if tick<20||tick==32 {31}else{127});
        let a=direct.infer(&Observation::from(x),Net::Walk);
        let expected=if tick==32 {2}else if tick==31 {0}else{1};
        if a.is_ok()!=(expected==0)||direct.md_state().map(|r|r.2)!=Some(expected){return Err(format!("guard failed at {tick}").into())}
    }
    direct.reset();direct.md_prepare(31);
    if direct.infer(&Observation::from([f32::NAN;61]),Net::Walk).is_ok(){return Err("NaN accepted".into())}
    ctrl.reset_for_home();
    if series(&mut ctrl,home)?!=series(&mut ctrl,home)?{return Err("reset mismatch".into())}
    let mut transitions=0;
    for k in 0..8 {
        ctrl.reset_for_home();
        let mut quiet=Sensors{positions:home,..Default::default()};
        quiet.imu.gravity=[0.,0.,-1.];
        for t in 0..(counts[k+1]+100){
            if t==50 && ctrl.start_skill(k)!=Ok(true){return Err("warm entry".into())}
            ctrl.md_prepare(31);
            let out=ctrl.step(&quiet,&PolicyCommand::default(),false,0.020,1.15)?;
            let id=if t>=50 && t<50+counts[k+1]{k+1}else{0};
            if ctrl.md_state().map(|r|r.0)!=Some(id)||out.drives_mouth{return Err(format!("handoff {k} tick {t}").into())}
        }
        transitions+=2;
    }
    let restored=config.map(|cfg|roundtrip(cfg,path,home)).transpose()?;
    let mut config_checked=false;
    if let Some(file)=std::env::var_os("MD_CHECK_CONFIG"){
        let mut setup=params::Params::load(Path::new(&file),true)?;
        selftrained_profile::configure(&mut setup,false)?;
        if setup.policy.walk.as_deref()!=Some(path)||setup.control.hz!=50||setup.bus.protocol!=params::BusProtocol::Feetech{
            return Err("wrong candidate configuration".into())
        }
        let cfg=setup.policy.resolved();
        let mut full=try_controller_for(&cfg,setup.safety.limp_fall,None)?.ok_or("missing controller")?;
        if !full.md_native(){return Err("missing native slot".into())}
        series(&mut full,home)?;
        config_checked=true;
    }
    ns.sort_unstable();
    Ok(json!({"bus_opened":false,"vectors":ROWS,"counts":counts,"max_action_error":raw,"max_target_error":target,
        "guard_ok":true,"reset_equal":true,"step_p99_us":ns[ROWS*99/100]/1000,"step_max_us":ns[ROWS-1]/1000,
        "over_20ms":ns.iter().filter(|v|**v>=20_000_000).count(),"offline_slot_sequence":restored,"transitions":transitions,"config_checked":config_checked}))
}
