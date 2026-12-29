"""The native AprilTag diagnostic should not reach the interactive prompt."""

import os
from pathlib import Path
import subprocess
import sys
import unittest


class StderrFilterTest(unittest.TestCase):
    def test_native_stderr_filter(self):
        script = """
import io
import os
import sys
from runner.stderr_filter import filter_apriltag_stderr

output = io.StringIO()
with filter_apriltag_stderr(output):
    os.write(2, b'Error, more than one new ')
    os.write(2, b'minima found.\\n')
    os.write(2, b'other native error\\n')
    sys.stderr.write('Python error\\n')
assert output.getvalue() == 'other native error\\nPython error\\n', repr(output.getvalue())
os.write(2, b'stderr restored\\n')
"""
        src = Path(__file__).resolve().parents[1] / "src"
        result = subprocess.run(
            [sys.executable, "-c", script],
            env={**os.environ, "PYTHONPATH": str(src)},
            capture_output=True,
            text=True,
            check=True,
        )
        self.assertEqual(result.stderr, "stderr restored\n")
