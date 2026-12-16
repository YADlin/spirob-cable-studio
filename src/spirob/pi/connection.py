"""1. Connection: SSH transports and the camera link; no motor calculations.

WorkstationSession runs on the Ubuntu workstation. The Raspberry Pi owns the motors and
the camera ("host": "pi" in rig.local.json).
Commands are newline-delimited JSON over SSH stdin; replies use SSH stdout.
The camera uses the existing authenticated HTTP service through SSH.
"""
import base64
import json
import queue
import re
import socket
import subprocess
import threading
import time
import tempfile
import uuid
from spirob.pi.run_storage import write_json, endpoint
from spirob.pi.hosts import remote_section
from spirob.pi.motion_profile import encode_profile
from spirob.rig import drive_hash
from pathlib import Path
from urllib.request import Request, build_opener, ProxyHandler


def camera_get(url, token, route='/health', timeout=1):
    request = Request(url + route, headers={'Authorization': 'Bearer ' + token})
    with build_opener(ProxyHandler({})).open(request, timeout=timeout) as reply:
        data = reply.read(12 * 1024 * 1024 + 1)
    if len(data) > 12 * 1024 * 1024:
        raise ValueError('Camera response exceeds size limit')
    return json.loads(data)


def camera_post(url, token, route, data, timeout=4):
    request = Request(url+route, json.dumps(data, allow_nan=False).encode(),
        {'Authorization':'Bearer '+token, 'Content-Type':'application/json'})
    with build_opener(ProxyHandler({})).open(request, timeout=timeout) as reply:
        return json.loads(reply.read(16384))


SAFE_WORD = re.compile(r'[A-Za-z0-9_./-]+')


def _checked(words, joiners=('&&',)):
    if any(word not in joiners and not SAFE_WORD.fullmatch(word) for word in words):
        raise ValueError('Remote paths must use simple names without spaces or shell characters.')
    return ' '.join(words)


# The Lab scripts that run on the Pi, by their old file names (the callers' vocabulary).
REMOTE_MODULES = {
    'actuation.py': 'spirob.pi.actuation',
    'run_storage.py': 'spirob.pi.run_storage',
    'diagnostics.py': 'spirob.pi.diagnostics',
    'camera_maintenance.py': 'spirob.pi.camera_maintenance',
}


def remote_command(rig, script, *arguments):
    """Command line that runs one Lab module on the Pi, from its deployed copy (root/src)."""
    pi = remote_section(rig)
    root = pi['runtime'].rstrip('/')
    return _checked(['cd', root + '/src', '&&', 'exec', pi['python'], '-u', '-m', REMOTE_MODULES[script],
                     '--rig', root + '/rig.local.json', *arguments])




def camera_command(rig):
    """Command line that starts the camera service on the Pi."""
    pi = remote_section(rig)
    root = pi['runtime'].rstrip('/')
    return _checked(['cd', root + '/src', '&&', 'exec', pi['python'], '-u', '-m', 'spirob.camera.server',
                     '--rig', root + '/rig.local.json'])


class WorkstationSession:
    """One live session. The GUI calls touch(); a stalled GUI stops its lease.

    No motion is retried after a lost acknowledgement. A new session starts disabled.
    """
    def __init__(self, rig, log_dir):
        self.rig = rig
        self.token = Path(rig['workstation_token_file']).expanduser().read_text().strip()
        self.url = 'http://127.0.0.1:8765'
        self.events = queue.Queue()
        self.closed = threading.Event()
        self.cancel = threading.Event()
        self.write_lock = threading.Lock()
        self.control = self.camera = None
        self.last_ui = time.monotonic()
        self.last_preview = 0.
        self.sequence = 0
        self.final = None
        self.max_seconds = 600
        self.difference_limit_mm = 70.
        self.motion_profile = None
        self.ssh_directory = tempfile.TemporaryDirectory(prefix='spirob-ssh-')
        self.log_dir = Path(log_dir).resolve()/'runs'/('session_'+uuid.uuid4().hex)
        self.log_dir.mkdir(parents=True, exist_ok=False)
        self.journal_lock = threading.Lock()
        self.journal = dict(decision='pending', session=None, remote_started=False,
                            endpoint=endpoint(rig), created_utc_ns=time.time_ns())
        self.review_path = self.log_dir/'run_review.json'
        self.update_journal()
        self.stderr = (self.log_dir / 'connection.log').open('a', buffering=1)

    def update_journal(self, **changes):
        with self.journal_lock:
            self.journal.update(changes)
            write_json(self.review_path, self.journal)

    def touch(self):
        self.last_ui = time.monotonic()

    def preview_received(self, age):
        # Called from the video reader and the display; an older frame never moves it back.
        self.last_preview = max(self.last_preview, time.monotonic() - max(0., age))

    def connect(self):
        """Start camera service and WSL owner. Neither operation enables motors."""
        common = self.launch_camera()
        # Persist intent before launch; even a lost session ID remains reviewable.
        self.update_journal(remote_started=True)
        self.control = subprocess.Popen(common + [self.rig['ssh_host'], remote_command(self.rig, 'actuation.py',
            '--max-seconds', str(self.max_seconds), '--difference-limit-mm', str(self.difference_limit_mm),
            *(['--motion-profile-b64', encode_profile(self.motion_profile)] if self.motion_profile else []),
            '--expect-drive-hash', drive_hash())],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.stderr, text=True, bufsize=1)
        threading.Thread(target=self._read, daemon=True).start()
        threading.Thread(target=self._heartbeat, daemon=True).start()

    def launch_camera(self):
        with socket.socket() as sock:
            if sock.connect_ex(('127.0.0.1', 8765)) == 0:
                raise RuntimeError('Close the previous Terminal A camera command before Connect.')
        self.events.put({'type':'starting', 'message':'Starting camera service; first launch may take up to 60 seconds'})
        common = ['ssh', '-T', '-o', 'ConnectTimeout=10', '-o', 'ServerAliveInterval=10',
                  '-o', 'ServerAliveCountMax=3', '-o', 'ControlMaster=auto',
                  '-o', 'ControlPath=' + str(Path(self.ssh_directory.name)/'control')]
        self.camera = subprocess.Popen(common + ['-o', 'ExitOnForwardFailure=yes',
            '-L', '127.0.0.1:8765:127.0.0.1:8765', self.rig['ssh_host'], camera_command(self.rig)],
            stdin=subprocess.DEVNULL, stdout=self.stderr, stderr=self.stderr)
        deadline = time.monotonic() + 60
        while time.monotonic() < deadline:
            if self.cancel.is_set():
                raise RuntimeError('Connection cancelled')
            if self.camera.poll() is not None:
                raise RuntimeError('Camera launch failed; inspect logs/connection.log')
            try:
                health = camera_get(self.url, self.token)
                if health.get('version') != '0.7.0':
                    raise RuntimeError('Camera runtime is old; run python3 setup.py deploy')
                break
            except (OSError, ValueError):
                time.sleep(.1)
        else:
            raise RuntimeError('Camera service did not become ready; inspect logs/connection.log')
        return common

    def send(self, action, **values):
        if self.control is None or self.control.poll() is not None:
            raise RuntimeError('Motor connection is not running')
        with self.write_lock:
            self.sequence += 1
            self.control.stdin.write(json.dumps(dict(id=self.sequence, action=action, **values), allow_nan=False) + '\n')
            self.control.stdin.flush()
            return self.sequence

    def _read(self):
        try:
            for line in self.control.stdout:
                try:
                    event = json.loads(line)
                except ValueError:
                    self.stderr.write(line)
                    continue
                if event.get('type') == 'closed':
                    self.final = event
                if event.get('session') and (event['session'] != self.journal.get('session') or event.get('type')=='closed'):
                    try:
                        self.update_journal(session=event['session'], final=self.final)
                    except OSError as exc:
                        self.stderr.write('Recovery journal write failed; laptop run is retained: '+str(exc)+'\n')
                self.events.put(event)
        finally:
            self.closed.set()
            self.events.put({'type': 'transport_closed', 'confirmed': self.final is not None})

    def _heartbeat(self):
        while not self.closed.wait(.25):
            if time.monotonic() - self.last_ui > 1:
                continue
            try:
                self.send('ping', preview_ok=time.monotonic() - self.last_preview < 1.5)
            except (OSError, RuntimeError):
                return

    def disconnect(self):
        """Await motor shutdown, then close camera service and our SSH transports."""
        self.cancel.set()
        if self.control is not None:
            try:
                self.send('disconnect')
            except (OSError, RuntimeError):
                pass
            self.closed.wait(25)
        if self.camera is not None:
            try:
                request = Request(self.url + '/shutdown-service', b'{}',
                                  {'Authorization': 'Bearer ' + self.token})
                with build_opener(ProxyHandler({})).open(request, timeout=4):
                    pass
            except OSError:
                pass
        for process in (self.control, self.camera):
            if process and process.poll() is None:
                process.terminate()
                try:
                    process.wait(3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
        self.closed.set()
        self.ssh_directory.cleanup()
        return self.final

    def finish_storage(self):
        """Close writers only. Retention is a separate, explicit post-run action."""
        if not self.stderr.closed:self.stderr.close()
        self.update_journal(final=self.final)

    def review_entry(self):
        from spirob.pi.run_storage import shutdown_confirmed
        return dict(self.journal, local_paths=[str(self.log_dir)],
                    shutdown_confirmed=shutdown_confirmed(self.final) if self.final else self.control is None,
                    recording=((self.final or {}).get('camera_shutdown') or {}).get('recording', {}))


class CameraSetupSession(WorkstationSession):
    """Camera transport only: never launches WSL or creates a motor run."""
    def __init__(self, rig):
        self.rig = rig
        self.token = Path(rig['workstation_token_file']).expanduser().read_text().strip()
        self.url = 'http://127.0.0.1:8765'
        self.events = queue.Queue(); self.cancel = threading.Event(); self.closed = threading.Event()
        self.control = self.camera = None; self.final = None; self.log_dir = None
        self.ssh_directory = tempfile.TemporaryDirectory(prefix='spirob-camera-setup-')
        self.stderr = (Path(self.ssh_directory.name)/'camera.log').open('a', buffering=1)
        self.last_ui = time.monotonic()
        self.identity = dict(session_id='SETUP_'+uuid.uuid4().hex, nonce=uuid.uuid4().hex)

    def connect(self):
        self.launch_camera()
        camera_post(self.url,self.token,'/preview/start',self.identity)
        threading.Thread(target=self._heartbeat,daemon=True).start()

    def _heartbeat(self):
        while not self.closed.wait(.5):
            if time.monotonic()-self.last_ui > 1: continue
            try:
                result=camera_post(self.url,self.token,'/preview/status',self.identity,timeout=2)
                if result['state'] in ('FAILED','COMPLETE'): raise RuntimeError(result.get('error') or 'Preview ended')
            except Exception as exc:
                self.events.put(dict(type='preview_failed',message=str(exc)));return

    def preview_received(self, age): pass

    def disconnect(self):
        self.closed.set(); self.cancel.set()
        try:
            if self.camera is not None:
                deadline=time.monotonic()+8
                while True:
                    result=camera_post(self.url,self.token,'/preview/stop',self.identity)
                    if result.get('thread_exited'): break
                    if time.monotonic()>deadline: raise RuntimeError('Camera setup stop was not confirmed')
                self.final=result
        finally:
            super().disconnect()
            self.stderr.close()
        return self.final
