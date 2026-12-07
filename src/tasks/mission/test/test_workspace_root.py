from mission import scan_task
from mission.apps import qr_manager


def test_workspace_root_follows_reorganized_mission_package(tmp_path, monkeypatch):
    workspace = tmp_path / 'workspace'
    mission = workspace / 'src' / 'tasks' / 'mission'
    mission.mkdir(parents=True)
    (mission / 'package.xml').touch()
    elsewhere = tmp_path / 'elsewhere'
    elsewhere.mkdir()
    monkeypatch.chdir(elsewhere)

    monkeypatch.setattr(scan_task, '__file__', str(mission / 'mission' / 'scan_task.py'))
    monkeypatch.setattr(qr_manager, '__file__', str(mission / 'mission' / 'apps' / 'qr_manager.py'))

    assert scan_task._workspace_root() == workspace
    assert qr_manager._workspace_root() == workspace
