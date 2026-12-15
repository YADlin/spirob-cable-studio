"""rig/ is read the way the docs say: which model is in use, and how it is named on screen."""
import hashlib
from pathlib import Path

from spirob.rig import model_label, model_xml, setup


def test_model_in_use_is_the_one_line_in_setup_json():
    xml = model_xml()
    assert xml.is_file() and xml.as_posix().endswith(setup()['robot']['model'])


def test_model_label_names_the_version_folder_and_the_hash_prefix():
    xml = model_xml()
    label = model_label(xml)
    version = xml.parent.name
    sha = hashlib.sha256(xml.read_bytes()).hexdigest()
    # Same digits as xml_in_sha256 in fit reports and model_hashes in campaign records.
    assert label == f'{version}/{xml.name} ({sha[:8]})'


def test_model_outside_rig_is_named_by_its_full_path(tmp_path):
    xml = tmp_path / 'other.xml'
    xml.write_text('<mujoco/>')
    assert model_label(xml).startswith(str(xml.resolve()) + ' (')
