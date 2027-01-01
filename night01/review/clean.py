"""Verify what the Git commit alone can restore. Local checkout, no remotes.
Uses CPython 3.12+ and the compiler of the sealed package via DUCK_CC.
"""
from pathlib import Path
import hashlib
import json
import os
import subprocess
import sys
import tarfile
import tempfile

def check():
    assert __debug__
    cc=Path(os.environ["DUCK_CC"]).resolve(strict=True)
    revision=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip()
    result={"commit":revision,"compiler":hashlib.sha256(cc.read_bytes()).hexdigest()}
    with tempfile.TemporaryDirectory(prefix="duck-verify-") as directory:
        root=Path(directory)
        with subprocess.Popen(["git","archive","--format=tar",revision],stdout=subprocess.PIPE) as archive:
            with tarfile.open(mode="r|",fileobj=archive.stdout,bufsize=1024*1024) as files:
                files.extractall(root,filter="data")
            assert archive.wait()==0
        def call(*args):
            return subprocess.check_output([sys.executable,*args],cwd=root,text=True,encoding='utf-8').strip()
        iso=["-I","-S"]
        package="night01/release/night01_main"
        lock=json.loads((root/"night01/FROZEN.json").read_bytes())
        assert lock["compiler_sha256"]==result["compiler"]
        assert not (root/"runs").exists()
        result["inputs"]=call(*iso,"night01/review/verify.py")
        for label in ("native01","formal01"):
            call("-S","-m","night01.checkpoint","restore",label)
        result["verification"]=call(*iso,"night01/review/verify.py","--results","--archives").splitlines()
        dll=root/"native.dll"
        subprocess.run([cc,"-shared","-o",dll,package+"/controller.c"],cwd=root,check=True)
        parity=json.loads(call(*iso,"night01/isolated.py",package,dll,"runs/nativecheckFinal"))
        result["vectors"]={k:v for k,v in parity.items() if k!="cases"}
        result["case_count"]=len(parity["cases"])
        result["walk_replay"]=json.loads(call(*iso,"night01/review/replay_walk.py",dll))
        saved=(root/"night01/REVIEW.html").read_bytes()
        call("-S","-m","night01.review.dashboard")
        assert (root/"night01/REVIEW.html").read_bytes()==saved
        result["dashboard_sha256"]=hashlib.sha256(saved).hexdigest()
    print(json.dumps(result,indent=1))

if __name__=="__main__":
    check()
