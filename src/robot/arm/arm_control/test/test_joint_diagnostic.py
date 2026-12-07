import time
from types import SimpleNamespace

from arm_control.joint_diagnostic import diagnose
from arm_control.sdk_backend import joint_diagnostics


class ReadOnlyArm:
    voltages = [24.1, 0, None, float('nan'), 24.1, 24.0, 99]
    servo_codes = [[0, 0]] * 4 + [[1, 40], [2, 40], [0, 40]]

    def get_err_warn_code(self):
        return 0, [15, 0]

    def get_servo_debug_msg(self, **_):
        return 1, [dict(servo_id=i, status=status, code=code, title='test')
                   for i, (status, code) in enumerate(self.servo_codes, 1)]


def test_snapshot_and_read_only_diagnosis(capsys):
    arm = ReadOnlyArm()
    fields = joint_diagnostics(arm)
    assert fields['joint_volts'] == [24.1, None, None, None, 24.1, 24.0]
    assert fields['servo_faults'] == {'J5': [1, 40], 'J6': [2, 40]}
    backend = SimpleNamespace(arm=arm, snapshot=lambda: dict(
        fields, connected=True, received=time.monotonic()))
    assert diagnose(backend) == 1  # J6 has invalid servo status; incomplete query.
    output = capsys.readouterr().out
    assert '当前检测到关节欠压 S40：J5\n' in output
    assert 'J6：诊断不可用' in output and 'J7' not in output
