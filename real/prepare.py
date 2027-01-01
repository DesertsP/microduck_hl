"""Build only in a private cache from pinned control.69, never the shared checkout."""
from pathlib import Path
import subprocess, sys, hashlib, json, shutil
here=Path(__file__).resolve().parent
deployment=here
work=Path(sys.argv[1]).resolve()
base=work.parent/'input'
frozen=here.parent/'policies/night01_main'
assert work.name=="src"
assert (work/'.private-md69-build').is_file()
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def read(p):return p.read_text(encoding='utf-8')
def edit(p,a,b):
    t=read(p)
    assert t.count(a)==1,(p,a)
    p.write_text(t.replace(a,b))
subprocess.run([sys.executable, "-I", "-B", "-S", frozen.parent/"verify.py"], check=True)
assert sha(base/'native/deployment-contract.json')=='8ac94b3903dc8af0f75b41281fb245907c0cccf85822530ff8848c8553391f1e'
out=work.parent/'test'
out.mkdir(exist_ok=True)
bundle=work.parent/'slots'
bundle.mkdir()
names=['walk']+json.loads(read(frozen/'manifest.json'))['slots']
meta={'id':'zero-shadow-01','files':{},'reference':{'frames':0},'slots':{}}
for i,(name,n) in enumerate(zip(names,[0,350,325,350,290,175,175,210,200],strict=True)):
    assert names==['walk','sitstand','crouch','idle_chest','ground_pick','kick_left','kick_right','hop_stable','roulade']
    filename=name+('.mdwalk' if i==0 else '.mdskill')
    # Compact slot references. All point to the same hash-checked frozen table.
    f=bundle/filename
    f.write_bytes(b'MDZ2027'+bytes([i]))
    meta['slots'][name]=dict(id=i,file=filename,sha256=sha(f),frames=n,count=1)
    meta['files'][filename]=sha(f)
shutil.copyfile(base/'native/deployment-contract.json',bundle/'deployment-contract.json')
shutil.copyfile(frozen/'controller.c',bundle/'native_walk.c')
meta['files']['native_walk.c']=sha(bundle/'native_walk.c')
(bundle/'export.json').write_text(json.dumps(meta,indent=1))
shutil.copyfile(frozen/'constants.bin',out/'constants.bin')
for f in bundle.iterdir():
    if f.name!='native_walk.c':
        shutil.copyfile(f,out/f.name)
subprocess.run([sys.executable,'-I','-B',deployment/'overlay.py',work,bundle],check=True)
dc=work/'duck-control/src'
rd=work/'robotd/src'
pins=','.join(f'("{v["file"]}",1,"{v["sha256"]}",{v["frames"]})' for v in meta['slots'].values())
(dc/'native_walk.rs').write_text(read(here/'native_zero.rs').replace('/* PINS */',pins))
policy=dc/'policy.rs'
s=read(policy)
a=s.index('        let selected=|p:')
b=s.index('        // Everything below',a)
policy.write_text(s[:a]+'''
        let required=["walk.mdwalk","sitstand.mdskill","ground_pick.mdskill","crouch.mdskill","idle_chest.mdskill","kick_left.mdskill","kick_right.mdskill","hop_stable.mdskill","roulade.mdskill"];
        let all:Vec<_>=std::iter::once(&paths.walk).chain(paths.sitstand.iter()).chain(paths.ground_pick.iter()).chain(paths.skills.iter()).collect();
        if paths.stand.is_some() || paths.sitstand.is_none() || paths.ground_pick.is_none() ||
            all.len()!=required.len() || all.iter().zip(required).any(|(p,n)|p.file_name().and_then(|v|v.to_str())!=Some(n) || p.parent()!=paths.walk.parent()) {
            return Err(PolicyError::Inference("native slot set mismatch".into()))
        }
''' + s[b:])
edit(policy,'if !crate::native_walk::selected(path) {ensure_runtime()?;}','if !crate::native_walk::selected(path) {return Err(PolicyError::Inference("non-native model refused".into()))}')
edit(policy,'std::iter::once(&mut self.walk).chain(self.skills.iter_mut())','std::iter::once(&mut self.walk).chain(self.sitstand.iter_mut()).chain(self.ground_pick.iter_mut()).chain(self.skills.iter_mut())')
edit(policy,'n.flags=31;', 'n.flags=if n.kind==0 {31} else {223};')
# Warm-up signals above exist only in the in-memory dry test, followed by reset.
main=rd/'main.rs'
s=read(main)
a=s.index('    if !matches!(&args.command,Some(Command::CheckWalk')
b=s.index('    if let Some(Command::CheckWalk',a)
main.write_text(s[:a]+'''    if !matches!(&args.command,Some(Command::CheckWalk{..})) {
        eprintln!("offline replay build only");return ExitCode::FAILURE;
    }
''' +s[b:])
edit(main,'d.name!=format!("md_{name}")','d.name!=name')
ctrl=rd/'control.rs'
edit(ctrl,'if !self.policy.has_ground_pick() {','if self.md_guarded() || self.md_still<50 {return Err("ground_pick needs settled walk")}\n        if !self.policy.has_ground_pick() {')
edit(ctrl,'pub fn sit_toggle(&mut self) -> Result<&\'static str, &\'static str> {','pub fn sit_toggle(&mut self) -> Result<&\'static str, &\'static str> {\n        if self.md_guarded() || (self.sit==Sit::Up && self.md_still<50){return Err("sit needs settled walk")}')
edit(ctrl,'if *phase >= self.skills.ground_pick_end_phase {','if *phase+1e-9 >= self.skills.ground_pick_end_phase {')
edit(ctrl,'if let Sit::Rising { remaining } = self.sit\n            && remaining <= 0.0','if let Sit::Rising { remaining } = self.sit\n            && remaining <= 1e-9')
(rd/'native_check.rs').write_text(read(here/'zero_check.rs'))
subprocess.run(['rustfmt','--edition','2024',dc/'native_walk.rs',rd/'native_check.rs'],check=True)
