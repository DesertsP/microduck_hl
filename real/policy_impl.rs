impl Policy {
    pub fn md_info(&self,net:Net)->Option<(usize,usize,i32,i32)>{
        if let Backend::Native(n)=&self.loaded_network(net)?.backend{
            Some((n.kind,n.frames(),n.status,n.phase()))
        }else{None}
    }
    pub fn md_prepare(&mut self,flags:i32){
        for nw in std::iter::once(&mut self.walk).chain(self.skills.iter_mut()){
            if let Backend::Native(n)=&mut nw.backend {n.flags=flags;}
        }
    }
    pub fn md_state(&self)->Option<(usize,usize,i32,i32)>{
        self.active.and_then(|net|self.md_info(net))
    }
}
