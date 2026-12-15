"""Every test runs against scratch copies of rig/ and lab.local.json, never the real ones.

Recorded data (~/SpiRob_Data) is only read here, by tests that skip when it is absent; the Lab
checks that write session logs get their own SPIROB_DATA (tests/lab/test_lab_checks.py)."""
import os
import shutil
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
SCRATCH = Path(tempfile.mkdtemp(prefix='spirob-tests-'))
shutil.copytree(REPO / 'rig', SCRATCH / 'rig')
(SCRATCH / 'lab.local.json').write_text('{}\n')
os.environ.update(SPIROB_RIG=str(SCRATCH / 'rig'), SPIROB_LAB_LOCAL=str(SCRATCH / 'lab.local.json'),
                  QT_QPA_PLATFORM='offscreen', MPLBACKEND='Agg',
                  MPLCONFIGDIR=str(SCRATCH / 'mpl'))
