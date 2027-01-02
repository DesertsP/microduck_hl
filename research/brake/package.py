"""Package the offline reviewed source and portable audit. No firmware or network."""
import sys,zipfile,hashlib,subprocess,io,tempfile
from pathlib import Path
from .portable import payload,DIR,sha
ROOT=DIR.parent
def package(out):
    lock,c=payload()
    assert lock['source'].startswith('503056db') and lock['params'][12]<0
    ref=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()
    extra=['LICENSE','policies/night01_main/constants.bin','q13/export_c.py','q13/candidate.py',
        'q13/balance/lock/lock.json','q13/balance/lock/student.c','v2/g37/original/merged.c',
        'v2/g37/unified/merged.c','v2/g37/unified/lock.json','impulse/frozen/impulse.c','sit/confirm6/assist.c','sit/confirm6.json',
        'advance/frozen/lock.json']
    assert sha((ROOT/extra[1]).read_bytes())==lock['constants']
    data=subprocess.check_output(['git','archive','--format=zip',ref,'brake',*extra])
    out.parent.mkdir(parents=True,exist_ok=True)
    files={'controller.c':c,'COMMIT.txt':(ref+'\n').encode(),'START.md':(DIR/'RELEASE.md').read_bytes().replace(b'](',b'](brake/').replace(b'](brake/https:',b'](https:')}
    with zipfile.ZipFile(io.BytesIO(data)) as archive:
        for info in archive.infolist():
            if not info.is_dir():files[info.filename]=archive.read(info)
    assert sha(files[extra[1]])==lock['constants']
    files['SHA256SUMS.txt']=''.join(sha(v)+'  '+k+'\n' for k,v in sorted(files.items())).encode()
    with zipfile.ZipFile(out,'x')as z:
        for k,v in sorted(files.items()):
            z.writestr(zipfile.ZipInfo(k),v,compress_type=zipfile.ZIP_DEFLATED,compresslevel=4)
    with tempfile.TemporaryDirectory(dir=out.parent)as tmp,zipfile.ZipFile(out)as z:
        assert z.testzip() is None
        z.extractall(tmp)
        for line in (Path(tmp)/'SHA256SUMS.txt').read_text().splitlines():
            h,path=line.split('  ',1)
            assert sha((Path(tmp)/path).read_bytes())==h
        subprocess.run([sys.executable,'-I','-B','brake/portable.py','--write'],cwd=tmp,check=True,stdout=subprocess.DEVNULL)
        assert (Path(tmp)/'local/brake/reconstructed.c').read_bytes()==c
    print(ref,len(files),out.stat().st_size,sha(out.read_bytes()))
if __name__=='__main__':package(Path(sys.argv[1]).resolve())
