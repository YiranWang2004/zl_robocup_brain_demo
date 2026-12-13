"""Check engine reuse and rejection without requiring a GPU."""
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import engines


class EngineTest(unittest.TestCase):
    def test_cache(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name in engines.NAMES:
                (root / (name + ".onnx")).write_bytes(b"m" * 2048)
            plan = root / "engines" / (engines.NAMES[0] + ".engine")

            def build(cmd, **kwargs):
                output = next(arg.split("=", 1)[1] for arg in cmd if arg.startswith("--saveEngine="))
                Path(output).write_bytes(b"e" * 2048)
                return subprocess.CompletedProcess(cmd, 0)

            with patch.object(engines, "MODELS", root), patch.object(engines, "target", return_value="GPU A") as gpu, \
                    patch.object(subprocess, "run", side_effect=build) as builder:
                with self.assertRaises(RuntimeError):
                    engines.engines(root)
                engines.engines(root, "trtexec")
                engines.engines(root)
                engines.engines(root, "trtexec")
                self.assertEqual(builder.call_count, 2)
                gpu.return_value = "GPU B"
                with self.assertRaises(RuntimeError):
                    engines.engines(root)
                gpu.return_value = "GPU A"
                plan.write_bytes(b"corrupt")
                with self.assertRaises(RuntimeError):
                    engines.engines(root)
                engines.engines(root, "trtexec")
                self.assertEqual(builder.call_count, 3)
                (root / (engines.NAMES[0] + ".onnx")).write_bytes(b"x" * 2048)
                with self.assertRaises(RuntimeError):
                    engines.engines(root)
                builder.side_effect = None
                builder.return_value = subprocess.CompletedProcess([], 1)
                with self.assertRaises(RuntimeError):
                    engines.engines(root, "trtexec")
                self.assertEqual(plan.read_bytes(), b"e" * 2048)

    def test_legacy_build(self):
        with patch.object(subprocess, "run", return_value=subprocess.CompletedProcess([], 1, "", "invalid option")):
            with self.assertRaisesRegex(RuntimeError, "invalid option"):
                engines.target(Path("."))


if __name__ == "__main__":
    unittest.main()
