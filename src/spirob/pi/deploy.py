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
import ast
import io
import json
from pathlib import Path
import re
import secrets
import shlex
import subprocess
import tarfile
from datetime import datetime, timezone

from spirob.paths import PACKAGE, REPO, RIG, RIG_LOCAL, data_root
from spirob.pi.connection import remote_command
from spirob.pi.hosts import is_pi, remote_section, RETIRED

# What the Pi runs: the modules the workstation starts there over SSH, plus the read-only serial
# diagnostic. The bundle is these and everything they import, nothing else (no GUI, no MuJoCo).
PI_ENTRY_POINTS = ('spirob.pi.actuation', 'spirob.pi.run_storage', 'spirob.pi.diagnostics',
                   'spirob.pi.camera_maintenance', 'spirob.camera.server', 'spirob.drive.diagnose')
PI_RIG_FILES = ('actuation.json', 'spool.json', 'setup.json')
REQUIREMENTS = REPO / 'requirements-pi.txt'


def ssh(rig, command, tty=False, **kw):
    return subprocess.run(['ssh', '-t' if tty else '-T', '-o', 'ConnectTimeout=10',
                           rig['ssh_host'], command], **({'check': True} | kw))


def _module_file(name):
    path = PACKAGE.parent.joinpath(*name.split('.'))
    for candidate in (path / '__init__.py', path.with_suffix('.py')):
        if candidate.is_file():
            return candidate
    return None


def pi_files():
    """Source files the Pi needs: PI_ENTRY_POINTS and every spirob module they import, at any
    depth (imports inside functions included), with the package __init__ files on the way."""
    seen, todo = set(), list(PI_ENTRY_POINTS)
    while todo:
        name = todo.pop()
        if name in seen or _module_file(name) is None:
            continue
        seen.add(name)
        parts = name.split('.')
        todo += ['.'.join(parts[:i]) for i in range(1, len(parts))]
        path = _module_file(name)
        package = name if path.name == '__init__.py' else name.rpartition('.')[0]
        for node in ast.walk(ast.parse(path.read_text())):
            if isinstance(node, ast.Import):
                todo += [alias.name for alias in node.names]
            elif isinstance(node, ast.ImportFrom):
                base = node.module or ''
                if node.level:
                    stem = package.split('.')[:len(package.split('.')) - node.level + 1]
                    base = '.'.join(stem + ([base] if base else []))
                todo += [base] + [f'{base}.{alias.name}' for alias in node.names]
    return sorted(_module_file(name) for name in seen if name.split('.')[0] == 'spirob')


def pi_bundle(rig_path=RIG_LOCAL):
    """The workstation's own code and rig inputs, so the Pi runs exactly what the GUI expects."""
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode='w:gz') as tar:
        for path in pi_files():
            tar.add(path, arcname='src/' + path.relative_to(PACKAGE.parent).as_posix())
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
    # Code and the single-file motor config.json from before the reorganisation are moved
    # aside, not deleted: rig/actuation.json and rig/spool.json replace that config.json.
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    ssh(rig, f'cd {root} 2>/dev/null && for old in lab spirob_cable spirob_experiment config.json; do '
             f'if [ -e "$old" ]; then mkdir -p retired_{stamp} && mv "$old" retired_{stamp}/; fi; done; true')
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
        from spirob.rig import model_label, model_xml
        model_ok, model_lines = check_config()
        print(f'Model XML in use (rig/setup.json): rig/model/{model_label(model_xml())}')
        print('Model XML check:\n  ' + '\n  '.join(model_lines))
        if not model_ok:
            print('WARNING: the model XML does not match the horizontal rig.')
        from spirob.pi.motion_profile import encode_profile
        from spirob.rig import drive_hash, setup
        extra = ['--motion-profile-b64', encode_profile(setup()['motion']), '--expect-drive-hash', drive_hash()]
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
