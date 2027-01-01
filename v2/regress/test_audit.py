"""Check evidence rejection without launching a simulator."""
from pathlib import Path
import tempfile
import unittest
import zipfile

from .audit import load, sha, verify
from .traces import verify_samples


class Evidence(unittest.TestCase):
    def test_retained_traces(self):
        self.assertEqual(verify_samples(), 10)

    def test_prototype_checksums(self):
        root = Path(__file__).parent / "evidence"
        index = load((root / "prototype.json").read_bytes())
        archive = root / "prototype.zip"
        self.assertEqual(sha(archive.read_bytes()), index["archive"])
        with zipfile.ZipFile(archive) as z:
            for name, info in index["superseded"].items():
                for filename, digest in info["files_sha256"].items():
                    self.assertEqual(sha(z.read(f"{name}/{filename}")), digest)

    def test_unsupported_numbers(self):
        for record in [b'{"x":0,"x":1}', b'{"a":NaN}', b'[1e999]']:
            with self.assertRaises(ValueError):
                load(record)

    def test_snapshots(self):
        root = Path(__file__).parent / "evidence"
        for name, verdict in (("shadow_full02", True), ("f39_check02", False)):
            path = root / name
            summary = verify(path)
            self.assertEqual(summary["totals"]["pairs"], 1632)
            self.assertEqual(summary["pass_regression"], verdict)
        out = Path("runs/v2/regress")
        out.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=out) as scratch:
            target = Path(scratch)
            for name in ("source.c", "knobs.json", "design.json", "complete.json", "stats.jsonl.gz", "summary.json"):
                (target / name).write_bytes((path / name).read_bytes())
            for name in ("source.c", "knobs.json", "design.json", "stats.jsonl.gz", "summary.json"):
                change = target / name
                good = change.read_bytes()
                change.write_bytes(good[:-7])
                with self.assertRaises((ValueError, OSError, EOFError)):
                    verify(target)
                change.write_bytes(good)


if __name__ == "__main__":
    unittest.main()
