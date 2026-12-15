"""The Raspberry Pi host mode: remote commands, the deployed bundle, and a GUI-free runtime.

Builds the exact bundle `spirob-pi deploy` sends, unpacks it, and runs the Pi's read-only
motor check and camera-service status/stop with the current interpreter.
"""
import io
import json
from pathlib import Path
import secrets
import subprocess
import sys
import tarfile
import tempfile
import time

REPO = Path(__file__).resolve().parents[2]
from spirob.pi import connection, hosts, run_storage, deploy

checks = []


def check(name, ok, detail=''):
    checks.append(ok)
    print(('PASS ' if ok else 'FAIL ') + name + ('' if ok else '  ' + str(detail)))


pi_rig = json.loads((REPO/'rig.local.example.json').read_text())
laptop_rig = {'ssh_host': 'user@laptop', 'wsl': {'user': 'user'}, 'windows': {}}

# 1. Commands for the Pi
pi_cmd = connection.remote_command(pi_rig, 'actuation.py', '--check-only')
check('Pi command runs the deployed package with the Pi venv',
      pi_cmd == 'cd /home/user/spirob-lab/src && exec /home/user/spirob-lab/.venv/bin/python -u -m '
                'spirob.pi.actuation --rig /home/user/spirob-lab/rig.local.json --check-only', pi_cmd)
check('Pi camera command starts spirob.camera.server locally',
      connection.camera_command(pi_rig).endswith('-m spirob.camera.server --rig /home/user/spirob-lab/rig.local.json'))
try:
    hosts.remote_section(laptop_rig)
    check('The retired laptop host is refused', False)
except ValueError:
    check('The retired laptop host is refused', not hosts.is_pi(laptop_rig))
try:
    connection.remote_command(dict(pi_rig, pi=dict(pi_rig['pi'], root='/home/user/my lab')), 'actuation.py')
    check('Paths with spaces are refused', False)
except ValueError:
    check('Paths with spaces are refused', True)
check('Run storage points at the Pi data folder',
      run_storage.endpoint(pi_rig) == {'host': pi_rig['ssh_host'], 'data_root': '/home/user/SpiRob_Data'})

# 2. The deployed bundle, unpacked into a scratch Pi root
with tempfile.TemporaryDirectory() as scratch:
    root = Path(scratch)
    rig_path = root/'workstation_rig.json'
    rig_path.write_text(json.dumps(pi_rig))
    bundle = deploy.pi_bundle(rig_path)
    with tarfile.open(fileobj=io.BytesIO(bundle)) as tar:
        names = tar.getnames()
        tar.extractall(root, filter='data')
    needed = {'src/spirob/paths.py', 'src/spirob/pi/actuation.py', 'src/spirob/pi/camera_maintenance.py',
              'src/spirob/drive/worker.py', 'src/spirob/camera/service.py', 'src/spirob/camera/server.py',
              'rig/actuation.json', 'rig/spool.json', 'rig/setup.json', 'rig.local.json', 'requirements-pi.txt'}
    check('Bundle holds the runtime, motor and capture code and the rig inputs', needed <= set(names), needed - set(names))
    check('Bundle carries no credentials', not any('token' in n or n.endswith('.key') for n in names))
    check('Bundle carries no GUI, analysis or fitting code',
          not any(n.startswith(('src/spirob/ui', 'src/spirob/identify', 'src/spirob/analysis', 'src/spirob/sim'))
                  for n in names))
    check('...nor the motor bench window or its plots (only what the Pi imports)',
          not any(n in names for n in ('src/spirob/drive/ui.py', 'src/spirob/drive/plots.py',
                                       'src/spirob/drive/theme.py', 'src/spirob/pi/deploy.py')),
          sorted(n for n in names if n.endswith('.py')))

    rig = json.loads((root/'rig.local.json').read_text())
    rig['pi'].update(root=str(root), data_root=str(root/'data'), token_file=str(root/'token.txt'),
                     python=sys.executable)
    (root/'rig.local.json').write_text(json.dumps(rig))
    (root/'token.txt').write_text(secrets.token_hex(32))
    (root/'data').mkdir()

    # -m from root/src: the bundle's own code runs, not the workstation's installed copy.
    run = lambda module, *args, **kw: subprocess.run(
        [sys.executable, '-u', '-m', module, '--rig', str(root/'rig.local.json'), *args],
        cwd=root/'src', capture_output=True, text=True, timeout=60, **kw)
    result = run('spirob.pi.actuation', '--check-only')
    reply = json.loads(result.stdout.strip().splitlines()[-1]) if result.stdout.strip() else {}
    check('Read-only motor check works on the Pi layout',
          reply.get('type') == 'check' and reply.get('host') == 'pi'
          and [a['device_id'] for a in reply.get('axes', [])] == [5, 7], result.stdout + result.stderr)
    from spirob.rig import drive_hash
    check('The Pi reads its motor settings from the deployed rig/ files',
          reply.get('drive_hash') == drive_hash(root/'rig') and reply.get('drive_hash_matches') is True,
          reply)
    result = run('spirob.pi.actuation', '--check-only', '--expect-drive-hash', '0000000000000000')
    reply = json.loads(result.stdout.strip().splitlines()[-1]) if result.stdout.strip() else {}
    check('A Pi whose rig files differ from the workstation says so', reply.get('drive_hash_matches') is False, reply)
    result = run('spirob.pi.actuation', '--expect-drive-hash', '0000000000000000', input='')
    reply = json.loads(result.stdout.strip().splitlines()[-1]) if result.stdout.strip() else {}
    check('...and refuses to open the motors', reply.get('type') == 'startup_failed'
          and 'spirob-pi deploy' in reply.get('message', ''), reply)

    result = run('spirob.pi.camera_maintenance')
    check('Camera status reports an idle Pi cleanly', result.returncode == 0 and 'No camera service' in result.stdout,
          result.stdout + result.stderr)
    # The real camera service code from the bundle, with a synthetic camera instead of /dev/video0.
    serve_code = (
        f"import sys; sys.path[:0] = [{str(root/'src')!r}]\n"
        "import spirob; assert spirob.__file__.startswith(" + repr(str(root)) + ")\n"
        "from spirob.camera.server import add_observer\n"
        "from spirob.camera.capture import LiveCameraService\n"
        "from spirob.camera.service import SyntheticCamera, serve\n"
        f"svc = LiveCameraService({str(root/'data')!r}, open({str(root/'token.txt')!r}).read().strip(), "
        "lambda: SyntheticCamera(fps=25))\n"
        "add_observer(serve(svc, '127.0.0.1', 8765), svc).serve_forever()\n")
    server = subprocess.Popen([sys.executable, '-u', '-c', serve_code], cwd=root,
                              stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
    try:
        for _ in range(100):
            if run('spirob.pi.camera_maintenance').stdout.startswith('Camera version'):
                break
            time.sleep(.1)
        status = run('spirob.pi.camera_maintenance')
        check('Camera status reads the authenticated service', status.stdout.startswith('Camera version 0.7.0'),
              status.stdout + status.stderr)
        stop = run('spirob.pi.camera_maintenance', '--stop')
        check('Camera stop closes an idle service', 'Idle camera service closed' in stop.stdout, stop.stdout + stop.stderr)
        server.wait(10)
    finally:
        if server.poll() is None:
            server.kill()

print(f'{sum(checks)}/{len(checks)} checks passed')
sys.exit(0 if all(checks) else 1)
