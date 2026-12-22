from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import yaml

from midas_hand_api import HandConfig, MidasHand, default_config_path, open_hands
from midas_hand_api import config, homing
from midas_hand_api.actuators.dynamixel_client import DynamixelReader


def test_legacy_is_right_and_partial_homing_stays_left(tmp_path, monkeypatch):
    legacy = tmp_path / "config.yaml"
    monkeypatch.setattr(config, "DEFAULT_CONFIG_PATH", legacy)
    legacy.write_text("motor_ids: [0, 1]\nhome_offsets: [0.4, 0.2]\n")
    right = HandConfig.load()
    assert right.side == "right" and right.home_offsets == (0.4, 0.2)
    assert HandConfig(calibration_path=legacy).for_homing(use_saved_ids=True).motor_ids == (0, 1)
    before = legacy.read_bytes()
    left = HandConfig(side="Left", motor_ids=(0, 1), home_offsets=(0.1, 0.3))
    left.save()
    replace(left.subset([1]), home_offsets=(0.7,)).save_merged_offsets([0])
    assert HandConfig.load(side="left").home_offsets == (0.1, 0.7)
    assert yaml.safe_load(default_config_path("left").read_text())["side"] == "left"
    with pytest.raises(ValueError):
        HandConfig.load(legacy, side="left")
    with pytest.raises(ValueError):
        left.save(legacy)
    with pytest.raises(ValueError):
        HandConfig.load(default_config_path("left"))
    assert legacy.read_bytes() == before


@pytest.mark.parametrize("side,sign", [
    ("left", np.array([1,1,-1,-1,1,1,-1,1,1,-1,1,1,-1])),
    ("right", np.ones(13)),
])
def test_command_feedback_and_homing(monkeypatch, side, sign):
    cfg = HandConfig(side=side, home_offsets=np.linspace(0.1, 1, 13))
    h = MidasHand(cfg, autoconnect=False)
    client = h.dxl_client = Mock()
    targets = np.linspace(-0.6, 0.6, 13)
    h.set_positions(targets)
    raw = client.write_desired_pos.call_args.args[1]
    np.testing.assert_allclose(raw, cfg.home_offsets_array + sign * targets)
    client.read_pos.return_value = raw
    client.read_vel.return_value = sign * targets
    np.testing.assert_allclose(h.read_pos(), targets, atol=1e-12)
    np.testing.assert_allclose(h.read_vel(), targets)
    home = Mock(return_value=1.0)
    monkeypatch.setattr(homing, "home_motor", home)
    entries = homing.THUMB_HOMING_TABLE + homing.FINGER_HOMING_TABLE
    homing._home_entries(h, entries, "test", [0.0] * 13, check_connected=False)
    assert [c.args[1:] for c in home.call_args_list] == [
        (i, sign[i] * direction, sign[i] * distance) for i, _, distance, direction in entries
    ]


def test_pair_alias_and_failure_cleanup(tmp_path, monkeypatch):
    a, b = tmp_path / "a", tmp_path / "b"
    b.symlink_to(a)
    left = HandConfig(side="left", port=str(a))
    right = HandConfig(port=str(b))
    events = []

    def connect(hand):
        events.append(("connect", hand.config.side))
        if hand.config.side == "right":
            raise OSError("missing board")

    monkeypatch.setattr(MidasHand, "connect", connect)
    monkeypatch.setattr(MidasHand, "close", lambda h: events.append(("close", h.config.side)))
    with pytest.raises(ValueError, match="same port"):
        with open_hands(left=left, right=right):
            pytest.fail()
    assert not events
    with pytest.raises(OSError):
        with open_hands(left=left, right=replace(right, port="other")):
            pytest.fail()
    assert events[-2:] == [("close", "right"), ("close", "left")]


def test_tactile_and_motor_state_independent(monkeypatch):
    monkeypatch.setattr(MidasHand, "connect", lambda h: setattr(h, "dxl_client", Mock()))
    sensors = [Mock(config=SimpleNamespace(port=p)) for p in ["left-pad", "right-pad"]]
    with open_hands(
        left=HandConfig(side="left", port="left-bus"),
        right=HandConfig(port="right-bus"),
        left_tactile=sensors[0],
        right_tactile=sensors[1],
    ) as hands:
        hands["left"].set_positions([0.3] * 13)
        hands["right"].dxl_client.write_desired_pos.assert_not_called()
        assert hands["left"].tactile_sensor is sensors[0]
        assert hands["right"].tactile_sensor is sensors[1]
    for sensor in sensors:
        sensor.close.assert_called_once()


def test_strict_read_rejects_cached_data():
    reader = DynamixelReader.__new__(DynamixelReader)
    reader.client = Mock()
    reader.client.handle_packet_result.return_value = False
    reader.operation = Mock()
    reader._data = np.array([42])
    assert reader.read_block()[0] == 42
    with pytest.raises(OSError):
        reader.read_block(strict=True)


def test_partial_homing_preserves_custom_signs_but_cannot_drive_teleop(tmp_path):
    path = tmp_path / "custom.yaml"
    cfg = HandConfig(side="left", calibration_path=path)
    with pytest.raises(ValueError, match="Reserved"):
        cfg.save(config.DEFAULT_CONFIG_PATH)
    replace(cfg, joint_signs=(1,) + (-1,) * 12, home_offsets=(0.3,) * 13).save_merged_offsets([0])
    partial = cfg.for_homing()
    assert partial.joint_signs[0] == 1 and partial.home_offsets[0] == 0.3
    with pytest.raises(ValueError, match="missing"):
        HandConfig.load(path, side="left", require_calibrated=True)
    replace(partial, home_offsets=(0.5,) * 13).save_merged_offsets(range(1, 13))
    loaded = HandConfig.load(path, side="left", require_calibrated=True)
    assert loaded.home_offsets == (0.3,) + (0.5,) * 12
    assert loaded.joint_signs == partial.joint_signs


def test_motion_profiles(tmp_path, monkeypatch):
    monkeypatch.setattr(config, "DEFAULT_CONFIG_PATH", tmp_path / "config.yaml")
    assert HandConfig.for_motion().side == "right"
    with pytest.raises(ValueError, match="explicit"):
        HandConfig.for_motion(side="left")
    with pytest.raises(FileNotFoundError):
        HandConfig.for_motion(side="left", port="left-port")
    left = HandConfig(side="left")
    left.save()
    with pytest.raises(ValueError, match="Home"):
        HandConfig.for_motion(side="left", port="left-port")
    replace(left, home_offsets=(0.5,) * 13).save()
    assert HandConfig.for_motion(side="left", port="left-port").port == "left-port"

def test_left_mount_rejects_old_calibration_and_respects_id_order(tmp_path):
    path = tmp_path / "legacy-left.yaml"
    path.write_text("side: left\njoint_signs: [-1, -1]\n")
    cfg = HandConfig(side="left", motor_ids=(6, 0, 11, 12), calibration_path=path)
    assert cfg.joint_signs == (-1, 1, 1, -1)
    subset = cfg.subset([0, 6])
    assert subset.motor_ids == (6, 0) and subset.joint_signs == (-1, 1)
    for action in (lambda: HandConfig.load(path, side="left"), cfg.for_homing,
                   lambda: cfg.save_merged_offsets([0])):
        with pytest.raises(ValueError, match="mount"):
            action()
    assert default_config_path("left").name == "config_left_horns_out.yaml"
