import math

import pytest

from arm_control.configuration import load_config
from arm_teleop.arm_input import ArmInput, normalize_key


def test_keypad_is_distinct_from_main_keyboard():
    assert normalize_key('KP_8') == normalize_key('KP_Up') == 'n8'
    assert normalize_key('8') == '8'
    assert normalize_key('period') == '.'
    assert normalize_key('KP_Decimal') == 'ndot'
    assert normalize_key('KP_Delete') == 'ndot'
    assert normalize_key('Delete') == 'Delete'


def test_simultaneous_base_and_arm_normalized():
    inp = ArmInput(mobile=True)
    for key in ['i', 'j', 'n8', 'n4']:
        inp.press(key)
    arm, base = inp.velocity(load_config())
    assert arm[:2] == pytest.approx([0.05 / math.sqrt(2)] * 2)
    assert base == pytest.approx([0.2, 0, 0.3])
    inp.release('n8')
    assert inp.velocity(load_config())[0][:3] == pytest.approx([0, 0.05, 0])
    assert inp.velocity(load_config())[1] == base


def test_single_arm_ignores_base_keys():
    inp = ArmInput()
    inp.press('i')
    assert inp.velocity(load_config()) == ([0.0]*6, [0.0]*3)


def test_space_requires_physical_release_before_restart():
    inp = ArmInput(mobile=True)
    inp.press('i')
    inp.press('n8')
    assert inp.press('space') == 'stop'
    inp.press('i')
    inp.press('n8')
    assert inp.velocity(load_config()) == ([0.0]*6, [0.0]*3)
    inp.release('n8')
    inp.press('n8')
    assert inp.velocity(load_config())[0][0] > 0


def test_s_changes_only_arm_and_no_autorepeat_toggle():
    inp = ArmInput(mobile=True)
    inp.press('i')
    inp.press('n8')
    inp.press('s')
    inp.press('s')
    arm, base = inp.velocity(load_config())
    assert inp.mode == 'RPY' and arm == [0]*6 and base[0] > 0
    inp.press('n8')
    assert inp.velocity(load_config())[0] == [0]*6
    inp.release('n8')
    inp.press('n8')
    assert inp.velocity(load_config())[0][4] > 0


def test_num5_is_edge_only_and_not_stop():
    inp = ArmInput()
    inp.press('n8')
    assert inp.press('n5') == 'clear_error'
    assert inp.press('n5') is None
    assert inp.velocity(load_config())[0][0] > 0
    inp.release('n5')
    assert inp.press('n5') == 'clear_error'


@pytest.mark.parametrize('key,action', [('n0', 'close'), ('ndot', 'open')])
def test_gripper_press_edges(key, action):
    inp = ArmInput()
    assert inp.press(key) == action
    assert inp.press(key) is None


def test_shift_strafe_and_k_only_stop_base():
    inp = ArmInput(mobile=True)
    inp.press('J')
    inp.press('n9')
    assert inp.velocity(load_config())[1] == [0, 0.2, 0]
    inp.press('k')
    arm, base = inp.velocity(load_config())
    assert base == [0]*3 and arm[2] == 0.05


@pytest.mark.parametrize('mode,index,maximum', [('XYZ', 0, .1), ('RPY', 4, math.radians(25))])
def test_arm_speed_scaling_does_not_change_base(mode, index, maximum):
    inp = ArmInput(mobile=True)
    inp.mode = mode
    inp.press('n8')
    inp.press('i')
    original_arm, original_base = inp.velocity(load_config())
    assert original_arm[index] == pytest.approx(maximum * .5)
    inp.set_arm_scale(1.)
    arm, base = inp.velocity(load_config())
    assert arm[index] == pytest.approx(maximum)
    assert base == original_base


@pytest.mark.parametrize('value', [0, 1.1, float('nan'), float('inf'), True, '0.5'])
def test_invalid_arm_scale_rejected(value):
    inp = ArmInput()
    with pytest.raises(ValueError):
        inp.set_arm_scale(value)
    assert inp.arm_scale == .5
