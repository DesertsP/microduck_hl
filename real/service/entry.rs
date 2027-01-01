let native_status=safety.feetech_control_status();
        trial::OFF.store(fresh.is_some()&&native_status.as_ref().is_some_and(|n|n.torque_state_confirmed==Some(false)&&n.all_joints_fresh&&!n.joints_held),Ordering::SeqCst);
        // The unloaded, supervised HOME ramp requires a valid IMU and the
        // existing fall guard. Walk admission and continued tracking require upright.
        let tilt=fresh.as_ref().and_then(|s|home_start::tilt_deg(s.imu.gravity));
        let upright=tilt.is_some_and(|a|a<=home_start::MAX_TILT_DEG);
        let valid_input=fresh.as_ref().is_some_and(|s|s.positions.iter().all(|v|v.is_finite())&&
           s.velocities.iter().all(|v|v.is_finite())&&s.imu.gyro.iter().all(|v|v.is_finite()&&v.abs()<2.)&&
           tilt.is_some()&&(trial.phase()!=2||upright));
        let feedback=native_status.as_ref().is_some_and(|n|n.imu_ready&&n.all_joints_fresh&&n.imu_mount_verified&&!n.joints_held
             &&n.torque_state_confirmed==Some(trial.armed));
        let low=bringup==Bringup::Limp;
        let safe=controller.as_ref().is_some_and(Controller::md_native)&&valid_input&&feedback&&safety.imu_ready()&&!safety.fallen()&&
                !powered_off&&!md_gate.locked&&state.policy_error.load().is_none()&&state.deployment_error.load().is_none()&&
                state.consecutive_errors.load(Ordering::Relaxed)==0&&state.torque_on_failure.load().is_none();
        if trial.armed&&!safe{
           let ok=[fresh.is_some(),valid_input,feedback,safety.imu_ready(),!safety.fallen(),!powered_off,
             !md_gate.locked,state.policy_error.load().is_none(),state.deployment_error.load().is_none(),
             state.consecutive_errors.load(Ordering::Relaxed)==0,state.torque_on_failure.load().is_none(),
             controller.as_ref().is_some_and(Controller::md_native),trial.phase()!=2||upright];
           let mut why=0u64;
           for (i,v) in ok.iter().enumerate(){if !*v{why|=1<<i;}}
           trial::GUARD_MASK.store(why,Ordering::SeqCst);
        }
        let home=upright&&bringup==Bringup::Ready&&state.home_start.load_full().is_some_and(|r|r.refusal(tick_start).is_none());
        match trial.tick(tick_start,safe,low,home){
          1=>{intents.stop();intents.set_enabled(false);intents.request_init();}
          2=>{intents.stop();intents.set_enabled(true);}
          3=>{intents.stop();intents.set_enabled(false);intents.request_init();}
          _=>{}
        }
        if trial.allowed(){if trial.phase()==2{intents.set_twist(trial.twist);}else{intents.stop();}}
        if trial.cut{
            intents.stop();intents.request_relax();
        }
