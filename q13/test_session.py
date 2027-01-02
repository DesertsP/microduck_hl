"""Local-only exercises. Mock capture transport and keep the archive in a tempdir."""
import contextlib,io,shutil,tempfile,unittest
from . import session as s
from unittest.mock import patch
class Tests(unittest.TestCase):
    def test_reject(self):
        for build,absent in [('mdzero69-q13',True),(s.BUILD,False)]:
            with self.assertRaises(ValueError):
                s.Session().feed(dict(kind='status',method='robot.zeroStatus',end_ns=0,data=dict(build=build,ort_absent=absent)))
        with self.assertRaises(ValueError):s.Session().report()
        with self.assertRaises(ValueError):s.Session().feed(dict(kind='frame',seq=2))
    def test_private_fixture(self):
        raw=s.SYS.parent/'out/sysid/20270101T091350Z-wood-4d04db98/samples.jsonl.gz'
        if not raw.exists():self.skipTest('requires local recording')
        with tempfile.TemporaryDirectory() as t, contextlib.redirect_stdout(io.StringIO()):
            dst=s.Path(t)
            cap=s.module('capture')
            def mock():
                temp=dst/'partial.jsonl.gz'
                with s.gzip.open(raw) as src:cap.archive(src,temp,'wood')
                out=dst/'samples.jsonl.gz'
                temp.rename(out)
                (dst/'SHA256SUMS').write_text(s.digest(out)+'  samples.jsonl.gz')
            orig=s.module
            with patch.object(s,'module',lambda name:cap if name=='capture' else orig(name)),patch.object(cap,'main',mock),patch.object(cap,'key_for_board',lambda:None),patch.object(s.sys,'argv',['session','--record']),patch.object(s.sys.stdin,'isatty',lambda:False):
                s.main()
            report=s.json.loads((dst/'session.json').read_text(encoding='utf8'))
            self.assertEqual(report['frames'],4501)
            self.assertTrue(report['ready'])
            self.assertIn('fallen',report['warnings'])
            self.assertEqual([(a['policy'],a['seq']) for a in report['segments'] if a['policy'] in ('sit','rise')],[('sit',2059),('rise',2225)])
            (dst/'SHA256SUMS').write_text('wrong')
            with self.assertRaises(ValueError):s.inspect(dst/'samples.jsonl.gz')
    def test_incomplete(self):
        with tempfile.TemporaryDirectory() as t:
            with self.assertRaises(RuntimeError):
                s.module('capture').archive([b'{"kind":"start"}'],s.Path(t)/'partial.jsonl.gz','wood')
if __name__=='__main__':unittest.main()
