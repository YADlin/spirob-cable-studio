"""The rig inputs: the only place they are read and written. Standard library only (the Pi uses it).

    rig/actuation.json   the RMCS-2303 drives: serial port, device IDs, payout direction, speeds
    rig/spool.json       spool and cable diameters (or a measured mm per revolution)
    rig/setup.json       robot model and table, camera placement, rest lengths and travel limits

Everything else (the Lab, the motor bench UI, the Pi, campaign snapshots, the fit) goes
through this module, so one edit here is seen everywhere.
"""
import copy
import hashlib
import json
from pathlib import Path

from spirob.paths import LAB_DEFAULTS, LAB_LOCAL, RIG

DRIVE_FIELDS = ('port', 'device_id', 'payout_sign', 'speed_mm_s', 'jog_speed_mm_s', 'acceleration_raw')
SPOOL_FIELDS = ('spool_diameter_mm', 'cable_diameter_mm', 'diameter_basis', 'calibrated_mm_per_rev')
FILES = ('actuation.json', 'spool.json', 'setup.json')
# Lab preferences that stay per machine (lab.local.json). Physical values live in rig/setup.json.
LOCAL_PREFERENCES = ('theme', 'analysis_mode', 'vision_method', 'marker_base_px')


def _read(name, rig_dir=None):
    return json.loads((Path(rig_dir or RIG) / name).read_text())


def _write(name, doc, rig_dir=None):
    path = Path(rig_dir or RIG) / name
    tmp = path.with_name(path.name + '.tmp')
    tmp.write_text(json.dumps(doc, indent=2, allow_nan=False) + '\n')
    tmp.replace(path)


def setup(rig_dir=None):
    return _read('setup.json', rig_dir)


def operating_speed_mm_s(rig_dir=None):
    """The cable speed ceiling every tool obeys: motion.max_speed_mm_s in rig/setup.json."""
    from spirob.pi.motion_profile import DEFAULT_SPEED, MAX_SPEED
    try:
        speed = float(setup(rig_dir)['motion']['max_speed_mm_s'])
    except (OSError, KeyError, TypeError, ValueError):
        return DEFAULT_SPEED
    return min(speed, MAX_SPEED)


def rig_path(relative, rig_dir=None):
    """A path written in rig/setup.json (relative to rig/) as an absolute path."""
    return (Path(rig_dir or RIG) / relative).resolve()


def model_xml(rig_dir=None):
    return rig_path(setup(rig_dir)['robot']['model'], rig_dir)


def model_label(xml, rig_dir=None):
    """Which model a file is, for people: 'v2_print_20261201/spirob_robot.xml (855a5376)'.

    The folder under rig/model/ names the version; the first 8 hex digits of the XML's SHA-256
    match `xml_in_sha256` in fit reports and the `model_hashes` of campaign records."""
    xml = Path(xml).resolve()
    models = (Path(rig_dir) if rig_dir else RIG).resolve() / 'model'
    try:
        name = xml.relative_to(models).as_posix()
    except ValueError:
        name = str(xml)
    return f'{name} ({hashlib.sha256(xml.read_bytes()).hexdigest()[:8]})'


# --- motors -------------------------------------------------------------------------

def drive_settings(rig_dir=None):
    """RigSettings (spirob.drive.config) from actuation.json + spool.json + setup.json."""
    from spirob.drive.config import RigSettings
    from spirob.drive.model import Settings
    actuation, spool, motion = _read('actuation.json', rig_dir), _read('spool.json', rig_dir), setup(rig_dir)['motion']
    if len(actuation['axes']) != 2 or len(spool['axes']) != 2:
        raise ValueError('rig/actuation.json and rig/spool.json describe exactly two cables')
    axes = tuple(Settings(**{k: a[k] for k in DRIVE_FIELDS}, **{k: s[k] for k in SPOOL_FIELDS},
                          rest_length_mm=motion['rest_lengths_mm'][i], setup_travel_mm=motion['setup_travel_mm'])
                 for i, (a, s) in enumerate(zip(actuation['axes'], spool['axes'])))
    return RigSettings(axes, actuation['active_axes'])


def save_drive_settings(cfg, rig_dir=None):
    """Split RigSettings back into actuation.json, spool.json and the rest lengths in setup.json."""
    actuation, spool, doc = _read('actuation.json', rig_dir), _read('spool.json', rig_dir), setup(rig_dir)
    actuation['active_axes'] = cfg.active_axes
    actuation['axes'] = [{'cable': i + 1, **{k: getattr(a, k) for k in DRIVE_FIELDS}} for i, a in enumerate(cfg.axes)]
    spool['axes'] = [{'cable': i + 1, **{k: getattr(a, k) for k in SPOOL_FIELDS}} for i, a in enumerate(cfg.axes)]
    rests = [a.rest_length_mm for a in cfg.axes]
    if all(r is not None for r in rests):
        doc['motion']['rest_lengths_mm'] = [float(r) for r in rests]
    _write('actuation.json', actuation, rig_dir)
    _write('spool.json', spool, rig_dir)
    _write('setup.json', doc, rig_dir)


def drive_hash(rig_dir=None):
    """Fingerprint of what moves the motors (actuation + spool). The Pi refuses to move on a mismatch."""
    digest = hashlib.sha256()
    for name in ('actuation.json', 'spool.json'):
        digest.update(json.dumps(_read(name, rig_dir), sort_keys=True, separators=(',', ':')).encode())
    return digest.hexdigest()[:16]


# --- the Lab ------------------------------------------------------------------------

def lab_config(local=True, rig_dir=None, defaults=None):
    """The Lab's settings: tool defaults, then rig/setup.json, then this machine's preferences.

    Paths come back relative to the repository (the Lab runs from there) or absolute."""
    config = json.loads(Path(defaults or LAB_DEFAULTS).read_text())
    doc = setup(rig_dir)
    camera = doc['camera']
    config['model'] = str(rig_path(doc['robot']['model'], rig_dir))
    config['model_check'] = copy.deepcopy(doc['robot']['table'])
    config['camera_calibration'] = str(rig_path(camera['calibration'], rig_dir))
    config['fit'] = str(rig_path(camera['lab_fit'], rig_dir))
    config.setdefault('centreline', {})['start_px'] = list(camera['centreline_start_px'])
    config.setdefault('live', {}).update(roi_polygon_px=copy.deepcopy(camera['roi_polygon_px']),
                                         root_seed_px=list(camera['root_seed_px']))
    config['comparison_setup'] = copy.deepcopy(camera['image_to_model'])
    config['motion_profile'] = copy.deepcopy(doc['motion'])
    if local and LAB_LOCAL.is_file():
        preferences = json.loads(LAB_LOCAL.read_text())
        config.update({k: preferences[k] for k in LOCAL_PREFERENCES if k in preferences})
        # The manual joint placement is image calibration of this machine's session, which can
        # carry image patches: it stays in lab.local.json, beside the alignment from rig/.
        if preferences.get('joint_profile') is not None:
            config['comparison_setup']['profile'] = copy.deepcopy(preferences['joint_profile'])
    return config


def save_setup(motion_profile=None, comparison_setup=None, rig_dir=None):
    """The Lab's Motion settings and Apply alignment write here, not to lab.local.json."""
    doc = setup(rig_dir)
    if motion_profile is not None:
        doc['motion'] = copy.deepcopy(motion_profile)
    if comparison_setup is not None:
        doc['camera']['image_to_model'] = dict(copy.deepcopy(comparison_setup), profile=None)
    _write('setup.json', doc, rig_dir)


def snapshot(rig_dir=None):
    """Frozen copy of the rig inputs for a campaign record, with the camera calibration."""
    out = {name: _read(name, rig_dir) for name in FILES}
    calibration = rig_path(out['setup.json']['camera']['calibration'], rig_dir)
    if calibration.is_file():
        out['camera_calibration'] = json.loads(calibration.read_text())
    out['drive_hash'] = drive_hash(rig_dir)
    return out
