"""Stage a local control.69 source tree or build it offline. Never install or run a service."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

HERE = Path(__file__).resolve().parent
SERVICE = HERE / "service"


def run_script(script, *args):
    subprocess.run([sys.executable, "-I", "-S", "-B", script, *args], check=True)


def omit_audio_assets(src):
    """The motion-only export does not distribute or embed upstream media."""
    module = src / "sounds/src/chorale/mod.rs"
    data = module.read_text(encoding="utf8")
    for name in ("wistful", "outer_wilds", "duck_strut"):
        signature = f"    pub fn {name}() -> Self {{"
        if data.count(signature) != 1:
            raise ValueError("Unexpected control.69 audio API")
        begin = data.index(signature) + len(signature)
        end = data.index("\n    }", begin)
        empty = '\n        // Motion-only build. No embedded scores.\n        Self::from_notes("disabled", 60., Vec::new())'
        data = data[:begin] + empty + data[end:]
    if "../../scores/" in data:
        raise ValueError("Unexpected media include")
    module.write_text(data, encoding="utf8", newline="\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--upstream", type=Path, required=True, help="local Git checkout of control.69")
    parser.add_argument("--contract", type=Path, required=True, help="private deployment-contract.json")
    parser.add_argument("--out", type=Path, required=True, help="new private directory outside both repositories")
    parser.add_argument("--target", choices=("source", "check", "host", "arm64"), default="source")
    parser.add_argument("--guard", type=Path, help="optional original private start.rs, exact hash required")
    args = parser.parse_args()
    dest = args.out.resolve()
    upstream = args.upstream.resolve()
    if dest.exists() or dest.is_relative_to(HERE.parents[1]) or dest.is_relative_to(upstream):
        parser.error("use a new output directory outside the repositories")
    if not shutil.which("rustfmt"):
        parser.error("rustfmt supporting edition 2024 is required")
    pin = json.loads((HERE / "source.json").read_bytes())
    guard = (args.guard or SERVICE / "start.rs").read_bytes()
    if args.guard and hashlib.sha256(guard).hexdigest() != pin["source_sha256"]["start.rs"]:
        parser.error("wrong private guard for this version")
    if not args.guard and b'if !args.fake { return Err(' not in guard:
        parser.error("unbound source must refuse the hardware backend")

    dest.mkdir(mode=0o700)
    run_script(HERE.parent / "runtime69/restore.py", upstream, dest / "input", "--contract", args.contract.resolve())
    src = dest / "src"
    shutil.copytree(dest / "input/runtime69", src)
    omit_audio_assets(src)
    (src / ".private-md69-build").touch(exist_ok=False)
    (dest / "start.rs").write_bytes(guard)
    run_script(SERVICE / "adapt.py", src)
    cfg = '[bus]\nprotocol="feetech"\n[control]\nhz=50\n[safety]\nlimp_fall=false\n'
    (dest / "test/fixture.toml").write_text(
        cfg + (HERE / "policy-only.toml").read_text(encoding="utf8"), encoding="utf8"
    )
    version = "mdzero69-" + pin["version"]
    if version not in (src / "robotd/src/trial.rs").read_text(encoding="utf8"):
        raise SystemExit("trial version does not match source.json")
    if (src / "duck-control/src/native_walk.c").read_bytes() != (
        HERE.parents[1] / "policies/night01_main/controller.c"
    ).read_bytes():
        raise SystemExit("wrong C source")
    print("Generated", version, "using", "private" if args.guard else "simulation-only", "guard")
    if args.target == "source":
        return
    env = dict(os.environ, COLUMNS="180", CARGO_TARGET_DIR=str(dest / "target"), CARGO_NET_OFFLINE="true",
               ZIG_GLOBAL_CACHE_DIR=str(dest / "zig"), DUCK_REVISION=version)
    # Same diagnostics as the field build. rustc 1.95 may panic when formatting a long warning.
    command = ["cargo", "check" if args.target == "check" else "build",
               "--message-format", "short", "--offline", "--locked", "-j1", "-p", "robotd", "--bin", "robotd"]
    binary = dest / "target/debug/robotd"
    if args.target == "arm64":
        command += ["--release", "--target", "aarch64-unknown-linux-gnu"]
        binary = dest / "target/aarch64-unknown-linux-gnu/release/robotd"
    subprocess.run(command, cwd=src, env=env, check=True)
    if args.target != "check":
        print(binary, hashlib.sha256(binary.read_bytes()).hexdigest())


if __name__ == "__main__":
    main()
