# The operator's action is dispatched by the original robot.do queue, exactly
# once. Stock seat/pose/busy arbitration is preserved. Dispatch does not imply
# execution: the by-slot telemetry reports successful motor writes separately.
(src/'action.rs').write_text(read(here/'action.rs'))
after('mod trial;', 'mod action;')
change('} else if queue_skill(state, intents, &p.skill) {','} else if action::request(&p.skill,||queue_skill(state, intents, &p.skill)) {')
before('    let mut md_gate=md_gate::Gate::new();','    let mut operator=action::Action::default();')
change('outcome("ground_pick", controller.start_ground_pick());','outcome("ground_pick",operator.start("ground_pick",||controller.start_ground_pick()));')
change('match controller.sit_toggle() {','match operator.start("sit_toggle",||controller.sit_toggle()) {')
change('let started = controller.start_skill(index);','let started=operator.start(&name,||controller.start_skill(index));')
change('if native {controller.md_prepare(flags);}', '''if native {
                    let slot=operator.authorized(snapshot.enabled,params.safety.deadman_ms);
                    controller.md_manual(flags,slot);
                }''')
change('let mut native_result=false;', '''let mut native_result=false;
        let mut output_slot=0usize;
        if !snapshot.enabled{operator.ended();}''')
change('native_result=native;', '''native_result=native;
                        if native {output_slot=controller.md_state().map_or(0,|m|m.0);}''')
change('if native {skip_native=true;}','if native {skip_native=true;operator.failure();}')
change('if native_result {','''if native_result {operator.written(output_slot,!applied.limits.is_empty());}
                    if native_result && output_slot==0 {''')
# No additional MD quiet-second admission rule on the stock hand controller.
# Retain native recovery lockout and the same pre-existing control.69 seat rules.
ctrl=src/'control.rs'
u=read(ctrl)
u=u.replace('if self.md_guarded() || self.md_still<50','if self.md_guarded()').replace('if self.md_guarded() || (self.sit==Sit::Up && self.md_still<50)','if self.md_guarded()')
u=u.replace('if self.md_still<50{return Err("wait for one second of quiet native walk")}','')
assert 'md_still<50' not in u
u+='''
impl Controller {
 pub fn md_manual(&mut self,health:i32,slot:usize){ self.policy.md_manual(health,slot); }
}
'''
ctrl.write_text(u)
v=read(pol)+'''
impl Policy {
    pub fn md_manual(&mut self,health:i32,slot:usize){
        for nw in std::iter::once(&mut self.walk).chain(self.sitstand.iter_mut()).chain(self.ground_pick.iter_mut()).chain(self.skills.iter_mut()){
            if let Backend::Native(n)=&mut nw.backend {
                // Never add autonomous get-up or other slot permissions.
                n.flags=health&31;
                if slot>0 && n.kind==slot && (health&31)==31 { n.flags|=64|128; }
            }
        }
    }
}
'''
pol.write_text(v)
# Cold bench requests now verify absence of authority at the actual native
# inference boundary. An API call by itself must never emit skill targets.
u=read(check)
a=u.index('        if ctrl.start_skill(j).is_ok()')
b=u.index('        for _ in 0..50 {',a)
u=u[:a]+'''        ctrl.start_skill(j)?;
        ctrl.md_manual(31,0);
        if ctrl.step(&s,&PolicyCommand::default(),false,0.02,1.).is_ok(){
            return Err("unexpected unarmed action".into())
        }
        ctrl.reset_for_home();
'''+u[b:]
a=u.index('    if ctrl.sit_toggle().is_ok() || ctrl.start_ground_pick().is_ok()')
b=u.index('    for _ in 0..50 {',a)
u=u[:a]+'''    for slot in [1,4] {
        if slot==1{ctrl.sit_toggle()?;}else{ctrl.start_ground_pick()?;}
        ctrl.md_manual(31,3);
        if ctrl.step(&s,&PolicyCommand::default(),false,0.02,1.).is_ok(){
            return Err("cross-slot grant".into())
        }
        ctrl.reset_for_home();
    }
'''+u[b:]
check.write_text(u)
