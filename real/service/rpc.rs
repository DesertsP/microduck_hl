if request.method=="robot.zeroStatus"{
           if let Some(id)=request.id.clone(){write_line(&mut write_half,&proto::Response::ok(Some(id),&trial::status())).await?;}
           continue
        }
        // Route pad requests to stock handlers. No trial state machine or timer.
        if !trial::public(&request.method)&&!matches!(request.method.as_str(),"robot.relax"|"robot.stop"){
           let pad=matches!(request.method.as_str(),"robot.move"|"robot.init"|"robot.enable"|"robot.head"|"robot.pose"|"robot.mouth"|"robot.shutdown")
                   &&trial::device(peer.uid(),peer.pid()).is_some();
           if !pad{
              if let Some(id)=request.id.clone(){
                write_line(&mut write_half,&proto::Response::err(Some(id),proto::Error::new(proto::code::INVALID_REQUEST,"unavailable on native walk service".to_string()))).await?;
              }
              continue
           }
           if request.method=="robot.move"{trial::pad_seen()}
        }
