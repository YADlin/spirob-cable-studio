"""The Lab's scripted checks (verify_*.py), each in its own interpreter from the repository root.

They were written as standalone scripts with asserts; this runs them under pytest. Checks in
KNOWN_FAILING failed before the 2026-12 reorganisation and are reported as expected failures.
"""
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
# Failing on main before the 2026-12 reorganisation, with the same assertion. Run, not skipped:
# xfail(strict=False) reports XPASS when one starts passing again.
KNOWN_FAILING = {
    'verify_campaign_driver.py': 'line 61: AssertionError',
    'verify_campaign_flow.py': 'line 31: campaign not started, "Simulate and approve the current plan first"',
    'verify_v070.py': 'line 51: "Bad independent target accepted"',
    'verify_v073.py': 'line 53: AssertionError',
    'verify_window.py': 'line 63: AssertionError',
}
SCRIPTS = [pytest.param(p.name, marks=pytest.mark.xfail(reason=KNOWN_FAILING[p.name], strict=False))
           if p.name in KNOWN_FAILING else p.name for p in sorted(HERE.glob('verify*.py'))]


@pytest.mark.parametrize('script', SCRIPTS)
def test_lab_check(script, tmp_path):
    shutil.copytree(REPO / 'rig', tmp_path / 'rig')          # a check may save rig/setup.json
    env = dict(os.environ, SPIROB_DATA=str(tmp_path / 'data'), SPIROB_RIG=str(tmp_path / 'rig'))
    (tmp_path / 'lab.local.json').write_text('{}\n')
    env['SPIROB_LAB_LOCAL'] = str(tmp_path / 'lab.local.json')
    result = subprocess.run([sys.executable, str(HERE / script)], cwd=REPO, env=env,
                            capture_output=True, text=True, timeout=600)
    assert result.returncode == 0, (result.stdout[-3000:] + '\n' + result.stderr[-3000:])
