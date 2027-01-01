"""Recreate the reviewed pre-overlay source tree from local Git objects only."""

import argparse
import hashlib
import io
import json
import os
from pathlib import Path
import subprocess
import tarfile
import tomllib


HERE = Path(__file__).resolve().parent
REV = "4d60c300c6d271feaafe75aa9b342cae42b4b9fe"
CONTRACT = "8ac94b3903dc8af0f75b41281fb245907c0cccf85822530ff8848c8553391f1e"
ENV = dict(os.environ, GIT_NO_LAZY_FETCH="1", GIT_TERMINAL_PROMPT="0",
           GIT_NO_REPLACE_OBJECTS="1", GIT_OPTIONAL_LOCKS="0")


def git(directory, *args):
    return subprocess.check_output(
        ["git", "-c", "core.autocrlf=false", *args], cwd=directory, env=ENV
    )


def check(data, expected, name):
    if hashlib.sha256(data).hexdigest() != expected:
        raise SystemExit(f"SHA-256 mismatch: {name}")


def verify(output):
    base = output / "runtime69"
    pins = json.loads((HERE / "runtime-pins.json").read_bytes())
    if len(pins) != 8:
        raise SystemExit("Expected the eight control.69 build inputs")
    pins.update({
        "duck-control/src/io.rs": "aeee259c68e091c2a588c637fef28fb8a696e9cdb0cae5a4bb3b4d4bba664377",
        "LICENSE": "c71d239df91726fc519c6eb72d318ec65820627232b2f796219e87dcf35d0ab4",
    })
    for name, expected in pins.items():
        check((base / name).read_bytes().replace(b"\r\n", b"\n"), expected, name)
    contract = output / "native/deployment-contract.json"
    if contract.exists():
        check(contract.read_bytes(), CONTRACT, contract)
    print("control.69: verified 8 pins, io.rs and LICENSE. Contract:",
          "verified" if contract.exists() else "not supplied")


def restore(upstream, output, contract):
    if output == upstream or upstream in output.parents:
        raise SystemExit("Choose a new private directory outside the upstream checkout")
    if contract:
        data = contract.read_bytes()
        check(data, CONTRACT, contract)
    workspace = tomllib.loads(git(upstream, "show", f"{REV}:Cargo.toml").decode())
    # Keep Cargo workspace source, without bundled media or model assets.
    raw = git(upstream, "archive", "--format=tar", REV, "--", ".cargo", "Cargo.toml",
              "Cargo.lock", "LICENSE", *workspace["workspace"]["members"],
              ":(exclude)**/*.mid", ":(exclude)**/*.duckscore", ":(exclude)**/*.onnx")
    output.mkdir(mode=0o700)
    base = output / "runtime69"
    base.mkdir()
    with tarfile.open(fileobj=io.BytesIO(raw)) as archive:
        source = (".rs", ".toml", ".lock", ".xml", ".h", ".c", ".hpp", ".cpp", ".html")
        files = (m for m in archive if m.isfile()
                 and (m.name.endswith(source) or Path(m.name).name.startswith("LICENSE")))
        archive.extractall(base, members=files, filter="data")
    # Never let an enclosing repository change the patch path prefix or index.
    subprocess.run(
        ["git", "-c", "core.autocrlf=false", "apply", "--no-index",
         "--unidiff-zero", "--whitespace=error-all", str(HERE / "native.patch")],
        cwd=base, check=True, env=dict(ENV, GIT_CEILING_DIRECTORIES=str(output)),
    )
    for name in ("duck-control/build.rs", "robotd/src/native_check.rs"):
        with (base / name).open("xb") as f:
            f.write((HERE / "additions" / name).read_bytes())
    if contract:
        (output / "native").mkdir()
        (output / "native/deployment-contract.json").write_bytes(data)
    verify(output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("upstream", type=Path, nargs="?")
    parser.add_argument("output", type=Path)
    parser.add_argument("--contract", type=Path)
    parser.add_argument("--verify", action="store_true")
    args = parser.parse_args()
    if args.verify:
        if args.upstream or args.contract:
            parser.error("--verify takes only the private output directory")
        verify(args.output)
    elif not args.upstream:
        parser.error("supply a local upstream Git checkout and a new output directory")
    else:
        restore(args.upstream.resolve(), args.output.resolve(), args.contract)
