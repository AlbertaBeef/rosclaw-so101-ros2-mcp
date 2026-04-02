"""Tests for SO-101 MCP server — validation logic (no ROS2 required).

ROS2 and MCP modules are mocked via conftest.py.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent / "src"))

from so101_mcp_server import SO101ROS2Bridge


class TestJointValidation:
    """Test joint position validation against safety limits."""

    def _make_bridge(self):
        bridge = object.__new__(SO101ROS2Bridge)
        return bridge

    def test_valid_positions(self):
        bridge = self._make_bridge()
        valid, msg = bridge.validate_joint_positions({"shoulder_pan": 0.0})
        assert valid
        assert msg == "OK"

    def test_position_at_limits(self):
        bridge = self._make_bridge()
        valid, _ = bridge.validate_joint_positions({"shoulder_pan": 2.058})
        assert valid
        valid, _ = bridge.validate_joint_positions({"shoulder_pan": -2.055})
        assert valid

    def test_position_exceeds_upper_limit(self):
        bridge = self._make_bridge()
        valid, msg = bridge.validate_joint_positions({"shoulder_pan": 3.0})
        assert not valid
        assert "out of range" in msg

    def test_position_exceeds_lower_limit(self):
        bridge = self._make_bridge()
        valid, msg = bridge.validate_joint_positions({"elbow_flex": -2.0})
        assert not valid
        assert "out of range" in msg

    def test_unknown_joint_name(self):
        bridge = self._make_bridge()
        valid, msg = bridge.validate_joint_positions({"fake_joint": 0.0})
        assert not valid
        assert "Unknown joint" in msg

    def test_multiple_joints_valid(self):
        bridge = self._make_bridge()
        valid, _ = bridge.validate_joint_positions({
            "shoulder_pan": 1.0,
            "shoulder_lift": -1.0,
            "elbow_flex": 0.5,
            "wrist_flex": 0.0,
            "wrist_roll": 0.0,
            "gripper": 0.0,
        })
        assert valid

    def test_gripper_limits(self):
        bridge = self._make_bridge()
        valid, _ = bridge.validate_joint_positions({"gripper": -0.175})
        assert valid
        valid, _ = bridge.validate_joint_positions({"gripper": 1.745})
        assert valid
        valid, _ = bridge.validate_joint_positions({"gripper": 2.0})
        assert not valid


class TestConstants:
    """Test that constants are consistent."""

    def test_all_joints_have_limits(self):
        for joint in SO101ROS2Bridge.ALL_JOINT_NAMES:
            assert joint in SO101ROS2Bridge.JOINT_LIMITS

    def test_all_joints_in_home(self):
        for joint in SO101ROS2Bridge.ALL_JOINT_NAMES:
            assert joint in SO101ROS2Bridge.HOME_POSITION

    def test_home_within_limits(self):
        bridge = object.__new__(SO101ROS2Bridge)
        valid, msg = bridge.validate_joint_positions(SO101ROS2Bridge.HOME_POSITION)
        assert valid, f"Home position invalid: {msg}"

    def test_joint_count(self):
        assert len(SO101ROS2Bridge.ARM_JOINT_NAMES) == 5
        assert len(SO101ROS2Bridge.ALL_JOINT_NAMES) == 6
