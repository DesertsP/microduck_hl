if request.method=="robot.zeroStatus"{
          if let Some(id)=request.id.clone(){
             write_line(&mut write_half,&proto::Response::ok(Some(id),&trial::status())).await?;
          }
          continue
        }
        let halt=matches!(request.method.as_str(),"robot.stop"|"robot.relax")||
          (request.method=="robot.enable"&&request.params.as_ref().is_some_and(|p|p.get("on")==Some(&serde_json::Value::Bool(false))&&p.get("toggle").is_none()))||
          (request.method=="robot.busCommand"&&request.params.as_ref().is_some_and(|p|p.get("action").and_then(|x|x.as_str())==Some("relax")));
        if halt{
            trial::halt();
            intents.stop();intents.request_relax();
            if let Some(id)=request.id.clone(){
             write_line(&mut write_half,&proto::Response::ok(Some(id),&serde_json::json!({"accepted":true,"confirmation":"check telemetry"}))).await?;
            }
            continue
        }
        if matches!(request.method.as_str(),"robot.move"|"robot.init"|"robot.enable"|"robot.shutdown") &&
            let Some(dev)=trial::device(peer.uid(),peer.pid()){
           let accepted=if request.method=="robot.shutdown"{
              trial::halt();intents.stop();intents.request_relax();false
           }else{trial::command(dev,&request.method,request.params.as_ref(),request.id.is_some())};
           if let Some(id)=request.id.clone(){
             let response=proto::IntentResult{accepted,reason:Some(if accepted{"operator request accepted"}else{"not ready or locked"}.to_owned())};
             write_line(&mut write_half,&proto::Response::ok(Some(id),&response)).await?;
           }
           continue
        }
        if !trial::public(&request.method){
           if let Some(id)=request.id.clone(){
              write_line(&mut write_half,&proto::Response::err(Some(id),proto::Error::new(proto::code::INVALID_REQUEST,"locked pad-only service".to_string()))).await?;
           }
           continue
        }
