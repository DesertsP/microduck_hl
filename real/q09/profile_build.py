"""Create only a replay binary accepting an independently resolved native profile."""
import sys, subprocess
from pathlib import Path
here=Path(__file__).resolve().parent
work=Path(sys.argv[1]).resolve()
subprocess.run([sys.executable,"-I","-B",Path(__file__).resolve().with_name("prepare.py"),work],check=True)
src=(here/"zero_check.rs").read_text()
start=src.index(" let mut cfg=setup.policy.resolved();")
end=src.index(" let mut paths=PolicyPaths",start)
src=src[:start]+''' let cfg=resolve_code(&setup,path)?;
 let file=|s:&str| path.with_file_name(format!("{s}.mdskill"));
'''+src[end:]
src=src.replace('paths.skills.push(file("handstand"));','for bad in ["handstand","roller_stand"] {paths.skills.push(file(bad));')
src=src.replace(" paths.skills.pop();"," paths.skills.pop();}")
src=src.replace('"offline":true','"offline":true,"resolved_toml":true,"extra_slot_rejections":2')
source=work/"robotd/src/native_check.rs"
source.write_text(src+(here/"profile.rs").read_text())
subprocess.run(["rustfmt","--edition","2024",source],check=True)
