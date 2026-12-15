"""The cable speed ceiling comes from rig/setup.json; the code keeps only hard caps."""
import json
import pytest
from spirob.drive.model import MAX_MOTOR_RPM, MAX_SPEED_MM_S, Rejected, Settings
from spirob.pi.motion_profile import MAX_SPEED, validate_profile
from spirob.rig import operating_speed_mm_s


def profile(speed):
    return dict(rest_lengths_mm=[250, 250], absolute_bounds_mm=[[170, 320], [170, 320]],
                max_speed_mm_s=speed, setup_travel_mm=150, difference_mm=150)


def test_rig_speed_is_the_operating_ceiling(tmp_path):
    (tmp_path / 'setup.json').write_text(json.dumps({'motion': profile(30.0)}))
    assert operating_speed_mm_s(tmp_path) == 30.0
    assert validate_profile(profile(30.0))['max_speed_mm_s'] == 30.0
    assert validate_profile(profile(30.0))['travel_mm'] == 80.0


def test_hard_caps_still_refuse_typos():
    assert MAX_SPEED == MAX_SPEED_MM_S == 50.0
    with pytest.raises(ValueError):
        validate_profile(profile(300.0))


def test_30_mm_s_fits_under_the_motor_rpm_cap():
    axis = Settings(device_id=5, diameter_basis='core', cable_diameter_mm=0.44, payout_sign=-1)
    rpm = axis.rpm_for_speed(30)            # 27.44 mm effective spool: ~2088 base RPM
    assert 2000 < rpm <= MAX_MOTOR_RPM
    with pytest.raises(Rejected):
        axis.rpm_for_speed(MAX_SPEED_MM_S + 1)
