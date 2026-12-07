import time

from robot_ui.rviz_embed import RvizEmbed
from robot_ui.x11_probe import matches_process


def test_requires_pid_host_and_main_window():
    args = [42, 'nuc', ('rviz2', 'rviz2'), None, False, 42, 'nuc']
    assert matches_process(*args)
    for index, invalid in ((0, 43), (1, 'laptop'), (1, ''), (2, ('other',)), (3, 123), (4, True)):
        changed = list(args)
        changed[index] = invalid
        assert not matches_process(*changed)


def test_discovery_timeout_and_cancellation_do_not_embed_old_results(app, pump, monkeypatch):
    def fail(*args):
        raise TimeoutError('synthetic timeout')
    monkeypatch.setattr('robot_ui.rviz_embed.probe_window', fail)
    embed = RvizEmbed(timeout=.05)
    messages = []
    embed.message.connect(messages.append)
    embed.attach(42, lambda: True)
    pump(lambda: bool(messages))
    assert embed.foreign is None and '嵌入失败' in embed.placeholder.text()
    embed.attach(43, lambda: True)
    generation = embed.generation
    embed.detach()
    embed.results.put((generation, 123, ''))
    embed._poll()
    assert embed.foreign is None
    pump(lambda: not embed.searching)
    embed.close()
