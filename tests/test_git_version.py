"""Check the version text cmake/GitVersion.cmake makes from what git says."""

import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
CMAKE = sys.argv.pop(1) if len(sys.argv) > 1 else "cmake"

# WOWEE_GIT_DESCRIBE, kVersion, and kVersionString less " (built <date>)".
CASES = [
    # A release: only the tag, whatever the branch.
    ("v3.1.56-0-g4ea3aba8", "v3.1.56", "v3.1.56"),
    ("v3.1.56-0-g4ea3aba8 master", "v3.1.56", "v3.1.56"),
    ("v3.1.56", "v3.1.56", "v3.1.56"),
    # Anything else: only what it was made from.
    ("v3.1.56-119-g4ea3aba8 master", "v3.1.56", "4ea3aba8 on master"),
    ("v3.1.56-10-g4ea3aba8", "v3.1.56", "4ea3aba8"),
    ("v3.1.56-0-g4ea3aba8-dirty master", "v3.1.56",
     "4ea3aba8 on master with uncommitted changes"),
    ("v2.0.3-preview-1-g4ea3aba8-dirty", "v2.0.3-preview",
     "4ea3aba8 with uncommitted changes"),
    # A branch named like a description is still a branch.
    ("v3.1.56-1-g4ea3aba8 fix/v1-2-gabc-dirty", "v3.1.56",
     "4ea3aba8 on fix/v1-2-gabc-dirty"),
    ('v3.1.56-1-g4ea3aba8 a"b', "v3.1.56", '4ea3aba8 on a\\"b'),
    # No tag.
    ("4ea3aba8 master", "4ea3aba8", "4ea3aba8 on master"),
    ("4ea3aba8-dirty", "4ea3aba8", "4ea3aba8 with uncommitted changes"),
]


class GitVersion(unittest.TestCase):
    def test_version_text(self):
        for describe, version, text in CASES:
            with self.subTest(describe), tempfile.TemporaryDirectory() as tmp:
                header = Path(tmp) / "version.hpp"
                subprocess.run(
                    [CMAKE, f"-DSRC_DIR={tmp}", f"-DOUT_FILE={header}",
                     f"-DIN_FILE={ROOT / 'include/core/version.hpp.in'}",
                     "-P", str(ROOT / "cmake/GitVersion.cmake")],
                    env={**os.environ, "WOWEE_GIT_DESCRIBE": describe}, check=True)
                source = header.read_text(encoding="utf-8")
                self.assertIn(f'kVersion = "{version}";', source)
                shown = re.search(r'kVersionString =\s+"(.*) \(built [\d-]+\)";', source)
                self.assertIsNotNone(shown, source)
                self.assertEqual(shown.group(1), text)


if __name__ == "__main__":
    unittest.main()
