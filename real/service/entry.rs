let native=controller.as_ref().is_some_and(Controller::md_native);
        let good=fresh.is_some()&&imu_warm&&safety.feetech_control_status().is_some_and(|n|
            n.imu_ready&&n.imu_mount_verified&&n.all_joints_fresh&&!n.joints_held&&n.torque_state_confirmed==Some(true));
        // Do not claim a repeated observation is fresh to the C ABI.
        let flags=md_gate.flags(tick_start,0,good);
        let mut skip_native=native&&flags&31!=31;
        let mut native_result=false;
