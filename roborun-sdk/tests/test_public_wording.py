"""Public wording checks, including an optional wheel supplied by packaging CI."""
import os
from pathlib import Path
import re
import zipfile

import pytest

SDK = Path(__file__).parents[1]
UI = "roborun_sdk/viewer/dashboard/"
FILES = ["index.html", "dashboard.css", "dashboard.js", "local-robot.js", "roving.html"]
BANNED = re.compile(r"\b(?:f-?al|mini-?max|dream-?labs?|s-?ol|h-?3|agent-?ic)\b", re.I)


def check(name, text):
    assert not BANNED.search(text), name


def test_public_wording():
    for name in ["README.md", "pyproject.toml", "src/roborun_sdk/cli.py", *("src/"+UI+n for n in FILES)]:
        check(name, (SDK/name).read_text())


def test_wheel_wording():
    path = os.environ.get("ROBORUN_TEST_WHEEL")
    if not path:
        pytest.skip("set ROBORUN_TEST_WHEEL to the SDK wheel under test")
    with zipfile.ZipFile(path) as z:
        metadata, = [n for n in z.namelist() if n.endswith(".dist-info/METADATA")]
        for name in [metadata, "roborun_sdk/_docs/README.md", *(UI+n for n in FILES)]:
            check(name, z.read(name).decode())
        # Also scan bundled examples, docs, code and distribution records.
        for name in z.namelist():
            check(name, name)
            try:
                text = z.read(name).decode("utf-8")
            except UnicodeDecodeError:
                continue
            check(name, text)
