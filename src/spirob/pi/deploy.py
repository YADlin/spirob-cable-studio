"""spirob-pi: set up and maintain the Raspberry Pi that owns the motors and the camera.

Standard library only. Every command reads rig.local.json ("host": "pi").

  spirob-pi deploy          copy the runtime code and rig/*.json to the Pi, sync its Python
  spirob-pi check           read-only check: model XML here, motor configuration on the Pi
  spirob-pi camera-status   is the camera service running?
  spirob-pi camera-stop     close an idle camera service
  spirob-pi pi-token        create/copy the shared camera token
  spirob-pi diagnostics     small evidence bundle (no images, no credentials)
  spirob-pi fetch SESSION   copy one raw Pi session folder to ~/SpiRob_Data/fetched
"""
import argparse
import io
import json
from pathlib import Path
import re
import secrets
import shlex
import subprocess
import tarfile
from datetime import datetime, timezone

from spirob.paths import LAB_DEFAULTS, LAB_LOCAL, PACKAGE, REPO, RIG, RIG_LOCAL, data_root
from spirob.pi.connection import remote_command
from spirob.pi.hosts import is_pi, remote_section, RETIRED

# The part of the repository the Pi runs: no GUI, no MuJoCo.
PI_PACKAGES = ('pi', 'camera', 'drive')
PI_MODULES = ('__init__.py', 'paths.py')
PI_RIG_FILES = ('actuation.json', 'spool.json', 'setup.json')
REQUIREMENTS = REPO / 'requirements-pi.txt'


def ssh(rig, command, tty=False, **kw):
    return subprocess.run(['ssh', '-t' if tty else '-T', '-o', 'ConnectTimeout=10',
                           rig['ssh_host'], command], **({'check': True} | kw))


def pi_bundle(rig_path=RIG_LOCAL):
    """The workstation's own code and rig inputs, so the Pi runs exactly what the GUI expects."""
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode='w:gz') as tar:
        for name in PI_MODULES:
            tar.add(PACKAGE / name, arcname='src/spirob/' + name)
        for package in PI_PACKAGES:
            for path in sorted((PACKAGE / package).glob('*.py')):
                tar.add(path, arcname=f'src/spirob/{package}/{path.name}')
        for name in PI_RIG_FILES:
            tar.add(RIG / name, arcname='rig/' + name)
        tar.add(rig_path, arcname='rig.local.json')
        tar.add(REQUIREMENTS, arcname='requirements-pi.txt')
    return buffer.getvalue()


def pi_token(rig):
    """The workstation and the Pi share one camera token. Create it once, then copy it over."""
    pi = remote_section(rig)
    token = Path(rig['workstation_token_file']).expanduser()
    if not token.is_file():
        token.parent.mkdir(parents=True, exist_ok=True)
        token.write_text(secrets.token_hex(32) + '\n')
        token.chmod(0o600)
        print('Created camera token', token)
    remote = shlex.quote(pi['token_file'])
    subprocess.run(['ssh', '-T', '-o', 'ConnectTimeout=10', rig['ssh_host'],
                    f'umask 077 && mkdir -p "$(dirname {remote})" && cat > {remote}'],
                   input=token.read_bytes(), check=True)


def pi_deploy(rig):
    pi = remote_section(rig)
    root, python = (shlex.quote(pi[k].rstrip('/')) for k in ('root', 'python'))
    # An idle camera service would keep running the old code; a busy one must not be touched.
    # Before the reorganisation the Pi ran root/lab/*.py; stop whichever copy is there.
    ssh(rig, f'if [ -x {python} ] && [ -d {root}/src/spirob ]; then '
             f'cd {root}/src && {python} -m spirob.pi.camera_maintenance --rig {root}/rig.local.json --stop; '
             f'elif [ -x {python} ] && [ -f {root}/lab/camera_maintenance.py ]; then '
             f'cd {root}/lab && {python} camera_maintenance.py --rig {root}/lab/rig.local.json --stop; fi')
    # Code from before the reorganisation is moved aside, not deleted.
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    ssh(rig, f'cd {root} 2>/dev/null && for old in lab spirob_cable spirob_experiment; do '
             f'if [ -d "$old" ]; then mkdir -p retired_{stamp} && mv "$old" retired_{stamp}/; fi; done; true')
    subprocess.run(['ssh', '-T', '-o', 'ConnectTimeout=10', rig['ssh_host'],
                    f'mkdir -p {root} && rm -rf {root}/src/spirob && tar -xzf - -C {root}'],
                   input=pi_bundle(), check=True)
    uv = '"$HOME/.local/bin/uv"'
    ssh(rig, f'{uv} venv --quiet --python 3.12 --allow-existing {root}/.venv && '
             f'{uv} pip sync --quiet --python {python} {root}/requirements-pi.txt && '
             f'mkdir -p {shlex.quote(pi["data_root"])}')
    pi_token(rig)
    print('Deployed the runtime and rig/{actuation,spool,setup}.json to', pi['root'], 'on', rig['ssh_host'])
    print('Next: spirob-pi check')


def lab_profile():
    """The motion profile the Lab would send: rig/setup.json, else the Lab settings."""
    setup = RIG / 'setup.json'
    if setup.is_file():
        return json.loads(setup.read_text()).get('motion')
    profile = None
    for path in (LAB_DEFAULTS, LAB_LOCAL):
        if path.is_file():
            profile = json.loads(path.read_text()).get('motion_profile', profile)
    return profile


def main():
    parser = argparse.ArgumentParser(prog='spirob-pi', description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--rig', type=Path, default=RIG_LOCAL, help='rig.local.json (default: in the repository)')
    commands = parser.add_subparsers(dest='command', required=True)
    for name in ('deploy', 'check', 'diagnostics', 'camera-status', 'camera-stop', 'pi-token'):
        commands.add_parser(name)
    p = commands.add_parser('fetch'); p.add_argument('session')
    args = parser.parse_args()
    if not args.rig.is_file():
        raise SystemExit(f'No {args.rig}. Copy rig.local.example.json there and fill in the Pi address.')
    rig = json.loads(args.rig.read_text())
    if not is_pi(rig):
        raise SystemExit(RETIRED)
    if args.command == 'deploy':
        pi_deploy(rig)
    elif args.command == 'pi-token':
        pi_token(rig)
    elif args.command in ('camera-status', 'camera-stop'):
        ssh(rig, remote_command(rig, 'camera_maintenance.py', *(['--stop'] if args.command == 'camera-stop' else [])))
    elif args.command == 'diagnostics':
        from spirob.pi.diagnostics import collect
        collect(rig)
    elif args.command == 'check':
        from spirob.analysis.model_check import check_config
        model_ok, model_lines = check_config()
        print('Model XML check:\n  ' + '\n  '.join(model_lines))
        if not model_ok:
            print('WARNING: the model XML does not match the horizontal rig.')
        extra = []
        profile = lab_profile()
        if profile:
            from spirob.pi.motion_profile import encode_profile
            extra = ['--motion-profile-b64', encode_profile(profile)]
        ssh(rig, remote_command(rig, 'actuation.py', '--check-only', *extra))
    elif args.command == 'fetch':
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,100}', args.session):
            raise ValueError('Use the exact session folder name from the window')
        remote = remote_section(rig)['data_root'].rstrip('/')
        target = data_root() / 'fetched'
        target.mkdir(parents=True, exist_ok=True)
        subprocess.run(['scp', '-r', rig['ssh_host'] + ':' + remote + '/' + args.session, str(target)], check=True)


def run():
    try:
        main()
    except subprocess.CalledProcessError as exc:
        raise SystemExit(f'Remote command failed (exit {exc.returncode}). See the plain-text message above.')
    except (OSError, ValueError) as exc:
        raise SystemExit(str(exc))


if __name__ == '__main__':
    run()
