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

    def test_package_version(self):
        cases = [("v3.1.62", "3.1.62"), ("v2.0.3-preview", "2.0.3-preview"),
                 ("3.1.62", "3.1.62"), ("4ea3aba8", "1.0.0"), ("42345678", "1.0.0"),
                 ("unknown", "1.0.0")]
        for version, package in cases:
            with self.subTest(version), tempfile.TemporaryDirectory() as tmp:
                header = Path(tmp) / "version.hpp"
                header.write_text(
                    f'inline constexpr const char* kVersion = "{version}";\n'
                    'inline constexpr const char* kBuildDate = "2027-01-01";\n',
                    encoding="utf-8")
                script = Path(tmp) / "print.cmake"
                script.write_text(
                    f'include("{(ROOT / "cmake/PackageVersion.cmake").as_posix()}")\n'
                    f'wowee_package_version(out "{header.as_posix()}" "1.0.0")\n'
                    'message(STATUS "package=${out}")\n', encoding="utf-8")
                result = subprocess.run([CMAKE, "-P", str(script)], check=True,
                                        capture_output=True, text=True)
                self.assertIn(f"package={package}\n", result.stdout)


if __name__ == "__main__":
    unittest.main()
