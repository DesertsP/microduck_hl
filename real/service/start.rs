// Only this service path may open hardware. CheckWalk has no bus entry.
fn zero_args(args:&Args)->Result<(),String>{
    if !trial::checks() || !md_gate::self_check(){return Err("interlock self check".into())}
    if matches!(args.command,Some(Command::CheckWalk{..})){return Ok(())}
    let root=Path::new(trial::ROOT);
    let cfg=args.params.as_deref().ok_or("explicit config required")?;
    if args.command.is_some()||args.no_policy||args.read_only||args.commissioning||args.sim.is_some()||
       args.vetbook.is_some()||args.unhealthy||args.busy||std::env::var_os("MD_RISE").is_some()||
       std::env::var("ORT_DYLIB_PATH").as_deref()!=Ok("/nonexistent/mdzero-disabled.so"){
       return Err("invalid trial arguments".into())
    }
    if !args.fake { return Err("No private board binding in this source export".into()); }
    if args.fake {
       let dir=cfg.parent().ok_or("isolated directory required")?;
       if !dir.is_absolute()||std::env::current_dir().ok().as_deref()!=Some(dir)||args.socket!=dir.join("bench.sock")||args.port.is_some()||
          std::env::var("MD_ZERO").as_deref()!=Ok("fixture")||cfg.file_name()!=Some("fixture.toml".as_ref()){
          return Err("refusing fake outside isolated socket".into())
       }
       trial::BENCH.store(true,Ordering::SeqCst);
    }else{
       if std::env::var("MD_ZERO").as_deref()!=Ok("mdzero69-q08")||
          cfg!=root.join("candidate.toml")||args.socket!=Path::new("/run/robotd.sock")||
          args.port.as_deref()!=Some("/dev/ttyS2")||std::env::current_exe().ok()!=Some(root.join("robotd-zero"))||
          !trial::protected(root,true)||!trial::protected(cfg,false)||!trial::protected(&root.join("robotd-zero"),false)||
          !trial::protected(Path::new("/run/mdzero69"),true)||!Path::new("/nonexistent/device-stop").is_file()||
          !std::fs::read_to_string("/etc/hostname").is_ok_and(|h|h.trim()=="unbound-device") {
          return Err("inactive or untrusted service installation".into())
       }
       use std::os::unix::fs::MetadataExt;
       if !std::fs::metadata("/run/mdzero69").is_ok_and(|m|m.mode()&0o777==0o700){return Err("private runtime directory required".into())}
    }
    Ok(())
}
