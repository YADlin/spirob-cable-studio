"""The two windows start in demo mode and keep running (no Pi, motors or camera).

Each is launched as the command would launch it and stopped after a few seconds; it passes if it is
still running then. Before 2026-12-15 `--demo` of the Lab stopped at start-up with an
UnboundLocalError, and nothing noticed.
"""
import os
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
COMMANDS = {
    'spirob-lab': 'from spirob.ui.app import main; main()',
    'spirob-motor': 'import sys; from spirob.drive.ui import main; sys.exit(main())',
}


@pytest.mark.parametrize('name', sorted(COMMANDS))
def test_demo_window_starts(name, tmp_path):
    env = dict(os.environ, SPIROB_DATA=str(tmp_path / 'data'), QT_QPA_PLATFORM='offscreen')
    process = subprocess.Popen([sys.executable, '-c', COMMANDS[name], '--demo'], cwd=REPO, env=env,
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        output, _ = process.communicate(timeout=20)
    except subprocess.TimeoutExpired:
        process.kill(); process.communicate()
        return
    pytest.fail(f'{name} --demo exited with {process.returncode}:\n{output[-3000:]}')
