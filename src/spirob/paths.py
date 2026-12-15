"""Where things live. Standard library only, so every part (the Pi included) can import it.

    <repo>/rig/              the rig inputs (tracked): actuation, spool, setup, calibration, model
    <repo>/rig.local.json    this machine: which host, SSH address, paths (not tracked)
    <repo>/lab.local.json    this machine's Lab preferences: theme, analysis mode (not tracked)
    ~/SpiRob_Data/           recorded data (never in git): runs/, fits/, demo/
                             override with the SPIROB_DATA environment variable
"""
import os
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
RIG = Path(os.environ.get('SPIROB_RIG', REPO / 'rig'))   # tests use a scratch copy
RIG_LOCAL = REPO / 'rig.local.json'
LAB_LOCAL = Path(os.environ.get('SPIROB_LAB_LOCAL', REPO / 'lab.local.json'))   # tests point it elsewhere
PACKAGE = Path(__file__).resolve().parent
LAB_DEFAULTS = PACKAGE / 'ui' / 'lab_defaults.json'
PLANS = REPO / 'plans'


def data_root():
    """Recorded data, outside the repository."""
    return Path(os.environ.get('SPIROB_DATA', Path.home() / 'SpiRob_Data')).expanduser()


def runs_root():
    return data_root() / 'runs'


def fits_root():
    return data_root() / 'fits'
