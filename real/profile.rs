fn resolve_code(setup:&params::Params,path:&Path)->ResultE<params::ResolvedPolicy>{
 let p=&setup.policy;
 if !p.custom_only||!p.enabled||p.mode!=params::Mode::Walk||p.gain!=5||p.skills.len()!=8{
     return Err("unexpected policy base".into())
 }
 selftrained_profile::validate_policy(p,setup.control.hz)?;
 let file=|s:&str| path.with_file_name(format!("{s}.mdskill"));
 for name in ["roller_stand","handstand"]{
    if p.skills.iter().filter(|d|d.name==name&&d.resolved_path().is_none()).count()!=1{
       return Err("missing explicit disabled skill".into())
    }
 }
 let mut cfg=p.resolved();
 if cfg.stand.is_some()||cfg.walk!=path||cfg.sitstand!=Some(file("sitstand"))||
    cfg.ground_pick!=Some(file("ground_pick"))||cfg.kick_left!=Some(file("kick_left"))||
    cfg.kick_right!=Some(file("kick_right"))||cfg.roulade!=Some(file("roulade"))||
    cfg.ground_pick_period!=5.8||cfg.skills.len()!=SKILLS.len()||cfg.action_scale!=1.||
    p.head_lowpass!=Some(1.)||p.legs_lowpass!=Some(1.)||cfg.head_lowpass.is_some()||cfg.legs_lowpass.is_some()||
    cfg.ground_pick_gain_ratio!=1.||cfg.ground_pick_action_scale!=1.{
     return Err(format!("resolved profile mismatch, names {:?}",cfg.skills.iter().map(|k|&k.name).collect::<Vec<_>>()).into())
 }
 // The daemon orders built-ins before custom skills. Verify each, then order
 // by the pinned native ABI. Never drop extra resolved entries or paths.
 cfg.skills.sort_by_key(|d|SKILLS.iter().position(|s|s.0==d.name));
 for (d,&(name,_,frames)) in cfg.skills.iter().zip(SKILLS.iter()){
   if name!=d.name||d.path!=Some(file(name))||d.duration!=frames as f64/50.||
     d.chain||d.unwind_s!=0.||d.command!=[0.;3]||d.unwind!=[0.;3]||d.entry_pose!=params::EntryPose::Standing{
      return Err("invalid resolved action".into())
   }
 }
 // These three fields are otherwise supplied by the installed ONNX manifest.
 cfg.ground_pick_end_phase=1.;
 cfg.sitstand_ramp_s=3.;
 cfg.sitstand_rise_s=4.;
 Ok(cfg)
}
