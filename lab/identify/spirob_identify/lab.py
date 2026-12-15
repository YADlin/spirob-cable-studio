"""Access to the Lab's own modules (campaign storage, CMA-ES) without copying them.

The identifier reads campaigns through the Lab's CampaignStore so there is one data
path. Only read-only entry points are used: CampaignStore(..., recover=False) never
writes, and nothing here imports the Lab's hardware or GUI modules.
"""
import subprocess
import sys
from pathlib import Path

LAB = Path(__file__).resolve().parents[2]
if str(LAB) not in sys.path:
    sys.path.insert(0, str(LAB))

from campaign_storage import CampaignStore  # noqa: E402
from cmaes import minimize as cma_minimize  # noqa: E402

DEFAULT_XML = LAB.parent / 'rig' / 'model' / 'v2_print_20261201' / 'spirob_robot.xml'


def git_state():
    """Commit and dirty flag of the Lab repository, for the fit report."""
    try:
        sha = subprocess.run(['git', '-C', str(LAB), 'rev-parse', 'HEAD'], capture_output=True, text=True,
                             check=True).stdout.strip()
        dirty = subprocess.run(['git', '-C', str(LAB), 'status', '--porcelain'], capture_output=True, text=True,
                               check=True).stdout.strip()
        branch = subprocess.run(['git', '-C', str(LAB), 'rev-parse', '--abbrev-ref', 'HEAD'], capture_output=True,
                                text=True, check=True).stdout.strip()
        return dict(commit=sha, branch=branch, dirty=bool(dirty))
    except (OSError, subprocess.CalledProcessError):
        return dict(commit=None, branch=None, dirty=None)


__all__ = ['LAB', 'DEFAULT_XML', 'CampaignStore', 'cma_minimize', 'git_state']
