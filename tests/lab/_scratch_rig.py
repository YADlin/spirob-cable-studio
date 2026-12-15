"""Imported first by checks that save Lab settings: point rig/ and lab.local.json at scratch copies
when the caller (pytest, tests/conftest.py) has not, so a direct run never edits the real ones."""
import os
import shutil
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
if 'SPIROB_RIG' not in os.environ or 'SPIROB_LAB_LOCAL' not in os.environ:
    scratch = Path(tempfile.mkdtemp(prefix='spirob-check-'))
    shutil.copytree(REPO / 'rig', scratch / 'rig')
    (scratch / 'lab.local.json').write_text('{}\n')
    os.environ.setdefault('SPIROB_RIG', str(scratch / 'rig'))
    os.environ.setdefault('SPIROB_LAB_LOCAL', str(scratch / 'lab.local.json'))
