"""Start one window. Experiment logic lives in connection, actuation and analysis."""
import argparse
import json
import os
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--demo', action='store_true', help='Recorded held images; no SSH or motors')
    parser.add_argument('--rig', type=Path, default=Path(__file__).parent/'rig.local.json')
    args = parser.parse_args()
    rig_path = args.rig.expanduser().resolve()
    os.chdir(Path(__file__).resolve().parent)
    if not args.demo and not rig_path.is_file():
        raise SystemExit('First run: python3 setup.py import --from /path/to/old/project/rig.local.json')
    from interface import QApplication, Window
    config = dict(json.loads(Path('config.json').read_text()),model='../rig/model/v1_20261013/spirob_robot.xml')
    if Path('lab.local.json').is_file():
        preferences=json.loads(Path('lab.local.json').read_text())
        for key in ('theme','comparison_setup','analysis_mode','motion_profile','vision_method','marker_base_px'):
            if key in preferences:config[key]=preferences[key]
    if args.demo:
        # The bundled photographs belong to the previous robot, not the new XML.
        config.update(model='../rig/model/v1_20261013/spirob_robot.xml',fit='../rig/calibration/pilot_fit.json')
        config.pop('comparison_setup',None);config.pop('motion_profile',None)
    fit = json.loads(Path(config.get('fit','../rig/calibration/pilot_fit.json')).read_text())
    rig = None if args.demo else json.loads(rig_path.read_text())
    application = QApplication([])
    if not args.demo:
        from model_check import check_model
        ok, lines = check_model(config['model'], config.get('model_check'))
        if not ok:
            from PySide6.QtWidgets import QMessageBox
            answer = QMessageBox.critical(None, 'Model XML does not match the rig',
                'The model in config.json does not describe the horizontal rig:\n\n' + '\n'.join(lines) +
                '\n\nFits and training with this XML will be wrong. Continue anyway?',
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            if answer != QMessageBox.Yes:
                raise SystemExit('Stopped: fix the model XML named in config.json (see python model_check.py).')
    window = Window(config, fit, rig, args.demo)
    window.show()
    application.exec()


if __name__ == '__main__':
    main()
