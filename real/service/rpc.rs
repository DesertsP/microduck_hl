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
            trial::ABORT.store(true,Ordering::SeqCst);
            intents.stop();intents.request_relax();
            if let Some(id)=request.id.clone(){
             write_line(&mut write_half,&proto::Response::ok(Some(id),&serde_json::json!({"accepted":true,"confirmation":"check telemetry"}))).await?;
            }
            continue
        }
        if !trial::public(&request.method){
           if let Some(id)=request.id.clone(){
              write_line(&mut write_half,&proto::Response::err(Some(id),proto::Error::new(proto::code::INVALID_REQUEST,"locked protected-zero service".to_string()))).await?;
           }
           continue
        }
