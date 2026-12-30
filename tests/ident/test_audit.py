"""Audit the actual CLI output without opening a device or starting a new run."""
from contextlib import redirect_stderr, redirect_stdout
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import sysid_cli
from tools.ident.audit_session import audit


class AuditTests(unittest.TestCase):
    def setUp(self):
        out = self.enterContext(tempfile.TemporaryDirectory())
        self.enterContext(patch.object(sysid_cli, "open_probe", side_effect=AssertionError))
        stream = io.StringIO()
        with redirect_stdout(stream), redirect_stderr(io.StringIO()):
            sysid_cli.main(["identify", "--sim", "--sim-retry", "--frames", "4",
                            "--axis", "pitch", "--json", "--output", out])
        self.folder = Path(json.loads(stream.getvalue())["directory"])

    def test_complete_session_and_swapped_records(self):
        result = audit(self.folder)
        self.assertEqual((result["mode"], result["frames"], result["stopped"]),
                         ("simulation", 16, 3))
        self.assertFalse(result["deployable"])
        # Same segment, different attempt, same record length.
        (self.folder / "capture-2.bin").write_bytes((self.folder / "capture-3.bin").read_bytes())
        with self.assertRaisesRegex(ValueError, "CRC"):
            audit(self.folder)

    def test_unconfirmed_stop_or_release(self):
        path = self.folder / "report.json"
        original = path.read_bytes()
        for field, value in (("stopped", 1), ("owner", 1), ("released", 3)):
            report = json.loads(original)
            report["final"][field] = report["events"][-1][field] = value
            path.write_text(json.dumps(report), encoding="utf8")
            with self.subTest(field=field), self.assertRaises(ValueError):
                audit(self.folder)

    def test_partial_or_unrelated_source(self):
        partial = self.folder / "capture-5.partial"
        partial.touch()
        with self.assertRaisesRegex(ValueError, "partial"):
            audit(self.folder)
        partial.unlink()
        path = self.folder / "source.json"
        source = json.loads(path.read_bytes())
        source["identity"][4] += 1
        path.write_text(json.dumps(source), encoding="utf8")
        with self.assertRaisesRegex(ValueError, "source"):
            audit(self.folder)
