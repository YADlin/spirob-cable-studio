"""The machine that owns the motors and the camera: a Raspberry Pi.

Standard library only, so every part can use it. rig.local.json must say "host": "pi".
(The Windows + WSL laptop host was retired in the 2026-12 reorganisation.)
"""

RETIRED = ('rig.local.json describes the retired Windows/WSL laptop host. The Raspberry Pi owns the '
           'motors and camera now: copy rig.local.example.json to rig.local.json and fill in the Pi.')


def is_pi(rig):
    return rig.get('host') == 'pi'


def remote_section(rig):
    """Settings for the Pi. Its paths derive from one 'root' folder, a copy of this repository's
    runtime part: root/src/spirob (code), root/rig/*.json (rig inputs), root/rig.local.json,
    root/.venv (Python). Recorded data goes to data_root."""
    if not is_pi(rig):
        raise ValueError(RETIRED)
    pi = dict(rig['pi'])
    root = pi['root'].rstrip('/')
    pi.setdefault('motor_repo', root)
    pi.setdefault('runtime', root)
    pi.setdefault('python', root + '/.venv/bin/python')
    return pi
