from arm_teleop.dashboard_model import EventHistory, action_availability, driver_event, system_cards
from arm_teleop.status_inbox import StatusInbox


def status(now=10):
    return dict(sent_at=now, owner='ours', enabled=False, allow_motion=True, limits={},
                feedback=dict(received=now, connected=True, stationary=True, queued=0, state=4, error=0))


def test_robot_freshness_is_independent_of_driver_freshness():
    value = status()
    assert system_cards(value, True, True, 10)['robot'] == ('已连接', 'good')
    value['feedback']['received'] = 9
    cards = system_cards(value, True, True, 10)
    assert cards['driver'][1] == 'good'
    assert cards['robot'][1] != 'good' and cards['fault'][0] == '未知'
    assert not action_availability(value, True, True, 10)['enable']
    cards = system_cards(value, False, False, 10)
    assert cards['owner'][0] == '未知' and cards['motion'][1] != 'good'


def test_buttons_and_fault_cards_follow_real_preconditions():
    value = status()
    assert action_availability(value, True, True, 10) == dict(claim=False, release=True, enable=True)
    value['feedback']['error'] = 15
    assert system_cards(value, True, True, 10)['fault'] == ('错误 15', 'bad')
    assert not action_availability(value, True, True, 10)['enable']
    assert driver_event(value, 'ours')[1] == 'ERROR'
    value['feedback'].update(error=0, stationary=False)
    assert not action_availability(value, True, True, 10)['enable']
    value.update(stop_pending=True, stop_ok=False)
    assert system_cards(value, True, True, 10)['motion'] == ('停止失败', 'bad')


def test_event_history_bounded_coalesced_filtered_and_clearable():
    history = EventHistory(capacity=3)
    history.add('one')
    history.add('two', 'WARN')
    history.add('two', 'WARN')
    assert len(history.entries) == 2 and history.entries[-1].count == 2
    assert len(history.rows(True)) == 1
    history.add('three')
    history.add('four', 'ERROR')
    assert [e.message for e in history.entries] == ['two', 'three', 'four']
    history.clear()
    assert not history.rows()


def test_inbox_rejects_stale_future_and_out_of_order_messages():
    inbox = StatusInbox(clock=lambda: 10)
    assert not inbox.put(status(9))
    assert not inbox.put(status(11))
    assert inbox.put(status(10))
    assert not inbox.put(status(9.9))
    latest, events, dropped = inbox.take()
    assert latest[0]['sent_at'] == 10 and len(events) == 1 and dropped == 0
    assert inbox.take()[1] == []


def test_inbox_suppresses_telemetry_churn_and_bounds_transition_queue():
    inbox = StatusInbox(clock=lambda: 10)
    for i in range(50):
        value = status()
        value['feedback']['pose_mm_rad'] = [i]*6
        assert inbox.put(value)
    latest, events, _ = inbox.take()
    assert latest[0]['feedback']['pose_mm_rad'] == [49]*6 and len(events) == 1
    for i in range(150):
        value = status()
        value['message'] = str(i)
        inbox.put(value)
    _, events, dropped = inbox.take()
    assert len(events) == 128 and dropped == 22
