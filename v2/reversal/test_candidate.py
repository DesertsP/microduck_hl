"""Read-only tests. No compiler, controller, physics, device or persisted test evidence."""
from contextlib import nullcontext
import csv
from io import BytesIO, StringIO
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

from . import candidate as c
from .candidate_summary import measures, pair


class Memory:
    """A virtual output directory for a replay of existing rows through the CLI writer."""
    def __init__(self):
        self.files = []
        self.contents = {}

    def exists(self):
        return bool(self.files)

    def mkdir(self, parents, exist_ok):
        if self.files or exist_ok:
            raise ValueError("overwrite")

    def __truediv__(self, name):
        def create(mode):
            if mode != "xb" or name in self.files:
                raise ValueError("duplicate write")
            self.files.append(name)

            def close(writer):
                self.contents[name] = writer.getvalue()
                BytesIO.close(writer)
            return type("Sink", (BytesIO,), {"close": close})()
        return SimpleNamespace(open=create, read_bytes=lambda: self.contents[name])


class StaticCandidateTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base, cls.end = c.read()
        cls.actor = "identical_fixture"
        cls.gains = [0.] * 12
        cls.knobs = c.encoded({cls.actor: cls.gains})

    def test_single_actor(self):
        self.assertEqual(c.variants(self.knobs), (self.actor, self.gains))
        for raw in (b"{}", b"[]", b'{"a":[],"a":[]}', c.encoded({"code": self.gains}),
                    c.encoded({"a": self.gains, "b": self.gains}),
                    c.encoded({"a": [True]*12}), c.encoded({"a": self.gains[:-1]})):
            with self.assertRaises(ValueError):
                c.variants(raw)

    def test_install_routes_only_candidate(self):
        # Exercise the exact adapter without compiling or executing the submitted source.
        y = np.zeros((2, 96))
        row = dict(ticks=2, refused=False, actor="adaptive", trajectory=c.sha(y.tobytes()))
        callback = MagicMock(return_value=(row, y, None))
        mock = SimpleNamespace(lab=SimpleNamespace(run=callback, policies={}))
        with (patch.object(c.bench, "compile_text", return_value="unused"),
              patch.object(c.ct, "CDLL", return_value=MagicMock())):
            c.install(mock, "mock", self.gains)
        mock.lab.run(9656000, "short14", "mat", actor="code", trace=True)
        callback.assert_called_once_with(9656000, "short14", "mat", actor="adaptive",
                                         knobs=self.gains, trace=True)
        self.assertIn("adaptive", mock.lab.policies)

    def test_invalid_pair(self):
        k = next(iter(self.base))
        a, block = self.base[k]
        y = np.column_stack([block[f] for f in c.COLUMNS])
        for change in (dict(drop=a["drop"]+.001), dict(config_sha256="0"*64),
                       dict(slip_mm=a["slip_mm"]+.25), dict(hold=True), dict(substeps=1)):
            r = dict(a, actor=self.actor, **change)
            with self.assertRaises(ValueError):
                c.validate(k, a, r, self.actor, y, {})

    def test_protection_and_new_reason(self):
        a, block = next(rec for rec in self.base.values()
                        if rec[0]["kind"] == "wood" and rec[0]["success"])
        b = dict(a, actor=self.actor, trajectory="0"*64, success=False, hard=["slide"])
        changed = pair((a, block), (b, block))
        self.assertEqual((changed["new_hard"], changed["protected"], changed["lost"]), (1, 1, 1))
        self.assertEqual(measures([changed])["new_hard_reasons"], "slide=1")
        a, block = next(rec for rec in self.base.values() if rec[0]["hard"] == ["fall"])
        b = dict(a, actor=self.actor, trajectory="0"*64, hard=["fall", "slide"])
        flags = pair((a, block), (b, block))
        self.assertEqual((flags["new_fall"], flags["new_hard"], flags["added_flags"]), (0, 1, "slide"))

    def test_read_only_identity_fixture(self):
        # Replay pre-existing q09 records into a virtual archive. This does not test C execution.
        store = Memory()
        def measured(k):
            r, block = self.base[k]
            return dict(r, actor="adaptive"), np.column_stack([block[f] for f in c.COLUMNS])
        fixture = SimpleNamespace(measured=measured)
        args = SimpleNamespace(out=store, knobs=SimpleNamespace(read_bytes=lambda: self.knobs),
                               source=SimpleNamespace(read_text=lambda encoding: "/* never executed */"))
        with (patch.object(c.run, "engines", return_value=nullcontext((None, fixture))),
              patch.object(c, "install"), patch.object(c, "read", return_value=(self.base, self.end)),
              patch.object(c.bench, "compile_text", side_effect=AssertionError("forbidden")),
              patch("builtins.print")):
            audit = c.execute(args)
            self.assertTrue(audit["protected_gates"])
            self.assertEqual(c.verify(store), audit)
            with self.assertRaises(ValueError):
                c.execute(args)
            counts = audit["counts"]
            self.assertEqual((counts["n"], counts["passed"], counts["fall"]), (1152, 987, 76))
            self.assertEqual((counts["new_hard"], counts["changed"], counts["protected"]), (0, 0, 0))
            summary = csv.DictReader(StringIO(store.contents["summary.csv"].decode()))
            total = next(r for r in summary if r["arm"] == r["kind"] == "all")
            self.assertEqual(total["wood_preserved"], "384")
            self.assertEqual(total["paired_stops"], "1076")
            self.assertEqual(total["sensor_reverse"], "35")
            store.contents["source.c"] = b"changed"
            with self.assertRaises(ValueError):
                c.verify(store)


if __name__ == "__main__":
    unittest.main()
