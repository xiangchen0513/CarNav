from arm_teleop.presentation import input_gate, key_function, pose_text


def test_gate_explains_read_only_fault_and_stop_failure():
    assert '只读' in input_gate({'allow_motion': False}, True, True)
    assert '物理急停' in input_gate({'stop_ok': False}, True, True)
    assert '有故障' in input_gate({'feedback': {'error': 31}}, True, True)
    assert '其他窗口' in input_gate({'owner': 'other'}, True, False)
    assert '超时' in input_gate({}, False, False)


def test_labels_do_not_confuse_top_digits_or_simulated_feedback():
    assert key_function('8', 'XYZ') == '未绑定'
    assert key_function('n8', 'XYZ') == '+X'
    assert 'Pitch' in key_function('n8', 'RPY')
    assert '暂无' in pose_text({}, False)
    assert '不代表实物' in pose_text({'pose_mm_rad': [0]*6}, True)


def test_enable_and_pending_stop_are_not_reported_as_enabled():
    assert '正在使能' in input_gate({'allow_motion': True, 'enabling': True}, True, True)
    assert '等待在途' in input_gate({'stop_pending': True}, True, False)
    assert '失败' in input_gate({'stop_pending': True, 'stop_ok': False}, True, False)


def test_recovery_guidance_distinguishes_state_queue_and_motion():
    status = dict(allow_motion=True, enabled=False, feedback={'state': 5, 'queued': 0})
    assert '确认 state=4' in input_gate(status, True, True)
    status['feedback'] = dict(state=4, queued=2)
    assert 'queue=2' in input_gate(status, True, True)
    status['feedback'] = dict(state=4, queued=0, stationary=False)
    assert '尚未稳定' in input_gate(status, True, True)


def test_expired_lease_and_state_five_show_full_recovery_order():
    status = dict(owner=None, feedback={'state': 5})
    hint = input_gate(status, True, False)
    assert hint.index('获取控制权') < hint.index('点使能') < hint.index('确认 state=4')
    assert 'state=4' in hint
    status['owner'] = 'other'
    assert '其他窗口' in input_gate(status, True, False)
    assert '超时' in input_gate(status, False, False)
