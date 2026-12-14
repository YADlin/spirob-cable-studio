"""Write the fitted model as a new XML next to nothing it could overwrite.

The source XML text is edited (comments kept): joint stiffness, damping and friction
loss, routing-site positions and the cable position-actuator gain. Mesh paths are
rewritten relative to the new file, so it loads from any folder. The file name carries
the version and the date: spirob_robot_v<version>_<YYYYMMDD>.xml.
"""
import datetime as dt
import hashlib
import os
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np


def fitted_name(version, date=None):
    date = date or dt.date.today()
    return f'spirob_robot_v{version}_{date:%Y%m%d}.xml'


def _fmt(v):
    return repr(float(np.float64(v)))


def export_xml(src_xml, mjm_fitted, params, x, destination, provenance):
    src_xml = Path(src_xml).resolve()
    destination = Path(destination).resolve()
    if destination.exists():
        raise FileExistsError(f'{destination} exists; choose another version.')
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    root = ET.fromstring(src_xml.read_text(), parser=parser)
    m = mjm_fitted
    joints = {m.joint(i).name: i for i in range(m.njnt)}
    for el in root.iter('joint'):
        name = el.get('name')
        if name in joints and joints[name] > 0:          # joint 1 (clamp) untouched
            i = joints[name]
            el.set('stiffness', _fmt(m.jnt_stiffness[i]))
            el.set('damping', _fmt(m.dof_damping[m.jnt_dofadr[i]]))
            if m.dof_frictionloss[m.jnt_dofadr[i]] > 0:
                el.set('frictionloss', _fmt(m.dof_frictionloss[m.jnt_dofadr[i]]))
    sites = {m.site(i).name: i for i in range(m.nsite)}
    for el in root.iter('site'):
        name = el.get('name')
        if name in sites and (name.startswith('c0_') or name.startswith('c1_')):
            el.set('pos', ' '.join(_fmt(v) for v in m.site_pos[sites[name]]))
    kp, kv = float(m.actuator_gainprm[0, 0]), float(-m.actuator_biasprm[0, 2])
    if 'log10_kp' in params.names:                      # only touch the actuators when kp was fitted
        for el in root.iter('position'):                # default class and any explicit actuators
            if el.get('kp') is not None or el.get('class') is not None:
                el.set('kp', _fmt(kp))
                el.set('kv', _fmt(kv))
    for el in root.iter('mesh'):
        f = el.get('file')
        if f and not os.path.isabs(f):
            el.set('file', os.path.relpath(src_xml.parent / f, destination.parent))
    lines = [f'Fitted by spirob_identify {provenance.get("tool_version")} on {provenance.get("date")}.',
             f'Source XML {src_xml.name} sha256 {hashlib.sha256(src_xml.read_bytes()).hexdigest()[:16]}.',
             f'Fit campaigns: {", ".join(provenance.get("fit", []))}; validation: {", ".join(provenance.get("validate", []))}.',
             f'Stages {provenance.get("stages")}; command: {provenance.get("command")}',
             'Absolute k2 is the XML prior (shapes under position control fix only stiffness ratios).',
             'Cable transmission gain/offset are rig properties, kept in fit_report.json, not in this XML.']
    root.insert(0, ET.Comment(' ' + ' '.join(lines).replace('--', '-') + ' '))
    destination.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(root).write(destination, encoding='unicode', xml_declaration=True)
    return destination
