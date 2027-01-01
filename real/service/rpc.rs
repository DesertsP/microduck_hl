if request.method=="robot.zeroStatus"{
           if let Some(id)=request.id.clone(){write_line(&mut write_half,&proto::Response::ok(Some(id),&trial::status())).await?;}
           continue
        }
        if !trial::public(&request.method)&&!matches!(request.method.as_str(),"robot.relax"|"robot.stop"){
           // robot.do notifications are held-key repeats, never a fresh one-shot.
           let once=request.method=="robot.do"&&request.id.is_some()&&request.params.as_ref().and_then(|x|x.get("skill")).and_then(|x|x.as_str()).is_some_and(|s|action::slot(s)>0);
           let cmd=matches!(request.method.as_str(),"robot.move"|"robot.init"|"robot.enable"|"robot.head"|"robot.pose"|"robot.mouth"|"robot.shutdown");
           if let Some(dev)=trial::device(peer.uid(),peer.pid()).filter(|_|cmd||once){
             if request.method=="robot.move"||once{action::seen(dev)}
           }else{
              if let Some(id)=request.id.clone(){
                write_line(&mut write_half,&proto::Response::err(Some(id),proto::Error::new(proto::code::INVALID_REQUEST,"unavailable on native service".to_string()))).await?;
              }
              continue
           }
        }
        if matches!(request.method.as_str(),"robot.init"|"robot.relax"|"robot.shutdown"){action::cancel();}
