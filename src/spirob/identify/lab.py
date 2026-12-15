"""The Lab pieces the identifier reuses (campaign storage, CMA-ES) and the rig inputs.

The identifier reads campaigns through the Lab's CampaignStore so there is one data
path. Only read-only entry points are used: CampaignStore(..., recover=False) never
writes, and nothing here imports the Lab's hardware or GUI modules.
"""
import json
import subprocess

from spirob.analysis.cmaes import minimize as cma_minimize
from spirob.campaign.storage import CampaignStore
from spirob.paths import REPO, RIG

LAB = REPO   # the repository root (kept under its old name for the fit reports)


def rig_setup():
    """rig/setup.json: model, camera placement, image-to-model mapping, motion profile."""
    return json.loads((RIG / 'setup.json').read_text())


DEFAULT_XML = RIG / rig_setup()['robot']['model']


def git_state():
    """Commit and dirty flag of the repository, for the fit report."""
    try:
        sha = subprocess.run(['git', '-C', str(REPO), 'rev-parse', 'HEAD'], capture_output=True, text=True,
                             check=True).stdout.strip()
        dirty = subprocess.run(['git', '-C', str(REPO), 'status', '--porcelain'], capture_output=True, text=True,
                               check=True).stdout.strip()
        branch = subprocess.run(['git', '-C', str(REPO), 'rev-parse', '--abbrev-ref', 'HEAD'], capture_output=True,
                                text=True, check=True).stdout.strip()
        return dict(commit=sha, branch=branch, dirty=bool(dirty))
    except (OSError, subprocess.CalledProcessError):
        return dict(commit=None, branch=None, dirty=None)


__all__ = ['LAB', 'DEFAULT_XML', 'CampaignStore', 'cma_minimize', 'git_state', 'rig_setup']
