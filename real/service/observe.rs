let hw=safety.feetech_control_status();
        let off=hw.as_ref().is_some_and(|n|n.torque_state_confirmed==Some(false));
        let on=hw.as_ref().is_some_and(|n|n.torque_state_confirmed==Some(true));
        trial::CYCLES.fetch_add(1,Ordering::Relaxed);
        trial::OFF.store(off&&fresh.is_some()&&hw.as_ref().is_some_and(|n|n.all_joints_fresh&&!n.joints_held),Ordering::Relaxed);
        trial::ARMED.store(on,Ordering::Relaxed);
        trial::PHASE.store(if off{0}else if driving{2}else{1},Ordering::Relaxed);
        trial::HOME.store(state.home_start.load_full().is_some_and(|g|g.refusal(Instant::now()).is_none()),Ordering::Relaxed);
        trial::READY.store(startup_pose_ready&&safety.imu_ready(),Ordering::Relaxed);
        if driving&&skip_native{trial::SKIPPED.fetch_add(1,Ordering::Relaxed);}
        if on&&!good{
           trial::GAPS.fetch_add(1,Ordering::Relaxed);
           trial::PEAK.fetch_max(state.consecutive_errors.load(Ordering::Relaxed).max(1) as u64,Ordering::Relaxed);
        }
