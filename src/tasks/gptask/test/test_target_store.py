import pytest

from gptask.target_store import load_target, save_target


def test_target_persists_and_can_be_changed(tmp_path):
    path = str(tmp_path / 'target.yaml')
    save_target('meat', 'grasp', path)
    assert load_target(path) == 'meat'
    save_target('drink', 'manual', path)
    assert load_target(path) == 'drink'


def test_invalidated_grasp_target_cannot_be_used_for_place(tmp_path):
    path = str(tmp_path / 'target.yaml')
    save_target('meat', 'manual', path)
    save_target(None, 'grasp_in_progress', path)
    with pytest.raises(ValueError, match='no valid target'):
        load_target(path)


def test_invalid_item_does_not_replace_valid_target(tmp_path):
    path = str(tmp_path / 'target.yaml')
    save_target('meat', 'manual', path)
    with pytest.raises(ValueError):
        save_target('invalid', 'manual', path)
    assert load_target(path) == 'meat'
