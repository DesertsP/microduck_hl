impl Controller{
    pub fn md_native(&self)->bool{self.policy.md_info(Net::Walk).is_some()}
    pub fn md_prepare(&mut self,flags:i32){self.policy.md_prepare(flags)}
    pub fn md_state(&self)->Option<(usize,usize,i32,i32)>{ self.policy.md_state() }
    fn md_guarded(&self)->bool{self.md_state().is_some_and(|(_,_,s,p)|s!=0||p!=0)}
}
