from __future__ import annotations

"""
ROSClaw SO-101 ROS2 MCP Server

SO-101 Robotic Arm MCP Server using ROS2.
Part of the ROSClaw Embodied Intelligence Operating System.

Features:
- ROS2 communication via rclpy
- 6-DOF joint position control (Feetech STS3215 servos)
- Gripper open/close
- Safety guards for joint limits
- State monitoring (joint states)

Hardware: SO-101 (6-DOF arm + gripper, Feetech STS3215 servos)
Protocol: ROS2 (Robot Operating System 2)

ROS2 Topics (consumed/produced by the lekiwi_motor_bridge node):
- /joint_states (sensor_msgs/JointState) — published by motor bridge at 50Hz
- /joint_commands (sensor_msgs/JointState) — subscribed by motor bridge for arm goals
"""

import asyncio
import logging
import threading
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from mcp.server.fastmcp import FastMCP

logger = logging.getLogger(__name__)

# Initialize MCP Server
mcp = FastMCP("rosclaw-so101")


@dataclass
class SO101State:
    """SO-101 robot state data."""
    timestamp: float
    joint_names: List[str]
    joint_positions: List[float]  # radians
    joint_velocities: List[float]
    joint_efforts: List[float]
    gripper_position: float = 0.0  # 0.0 = open, 1.0 = closed


class SO101ROS2Bridge(Node):
    """
    SO-101 ROS2 Communication Bridge.

    Publishes position commands to /joint_commands and subscribes to
    /joint_states for feedback. The downstream lekiwi_motor_bridge node
    handles Feetech servo communication.
    """

    # SO-101 joint names (motor IDs 1-6 on Feetech bus)
    ARM_JOINT_NAMES = [
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_roll",
    ]

    GRIPPER_JOINT_NAME = "gripper"

    ALL_JOINT_NAMES = ARM_JOINT_NAMES + [GRIPPER_JOINT_NAME]

    # Safety limits from SO-101 URDF (calibrated, radians)
    JOINT_LIMITS = {
        "shoulder_pan":  (-2.055, 2.058),
        "shoulder_lift": (-2.018, 2.018),
        "elbow_flex":    (-1.653, 1.654),
        "wrist_flex":    (-1.786, 1.790),
        "wrist_roll":    (-3.194, 4.120),
        "gripper":       (-0.175, 1.745),
    }

    # Velocity limit for all joints (STS3215 servos)
    MAX_VELOCITY = 10.0  # rad/s

    # Home position (all joints centered)
    HOME_POSITION = {
        "shoulder_pan":  0.0,
        "shoulder_lift": 0.0,
        "elbow_flex":    0.0,
        "wrist_flex":    0.0,
        "wrist_roll":    0.0,
        "gripper":       0.0,
    }

    # Gripper limits (radians)
    GRIPPER_OPEN = -0.175
    GRIPPER_CLOSED = 1.745

    # MuJoCo Jaw joint range (SO-100 mesh geometry limits)
    MUJOCO_JAW_OPEN = 0.6
    MUJOCO_JAW_CLOSED = 0.0

    # Mapping from ROS2 joint names to MuJoCo joint/actuator names
    # MuJoCo model: so_arm100.xml from Ekumen-OS/lekiwi (DeepMind Menagerie)
    ROS2_TO_MUJOCO = {
        "shoulder_pan":  "Rotation",
        "shoulder_lift": "Pitch",
        "elbow_flex":    "Elbow",
        "wrist_flex":    "Wrist_Pitch",
        "wrist_roll":    "Wrist_Roll",
        "gripper":       "Jaw",
    }

    # Default MuJoCo model path (relative to rosclaw package specs/)
    DEFAULT_MODEL_PATH = "so_arm101/so_arm101.xml"

    def __init__(self, node_name: str = "so101_mcp_bridge"):
        super().__init__(node_name)

        self._current_state: Optional[SO101State] = None
        self._connected = False

        # ROS2 Subscribers
        self._joint_sub = self.create_subscription(
            JointState,
            "/joint_states",
            self._joint_state_callback,
            10,
        )

        # ROS2 Publishers — arm position commands
        self._joint_cmd_pub = self.create_publisher(
            JointState,
            "/joint_commands",
            10,
        )

        self.get_logger().info("SO-101 MCP Bridge initialized")

    def _joint_state_callback(self, msg: JointState):
        """Callback for joint state updates from motor bridge."""
        # Filter to only arm joints (ignore wheel joints if present)
        names = []
        positions = []
        velocities = []
        efforts = []

        for i, name in enumerate(msg.name):
            if name in self.ALL_JOINT_NAMES:
                names.append(name)
                positions.append(msg.position[i] if i < len(msg.position) else 0.0)
                velocities.append(msg.velocity[i] if i < len(msg.velocity) else 0.0)
                efforts.append(msg.effort[i] if i < len(msg.effort) else 0.0)

        if not names:
            return

        # Compute normalized gripper position (0=open, 1=closed)
        gripper_pos = 0.0
        if self.GRIPPER_JOINT_NAME in names:
            idx = names.index(self.GRIPPER_JOINT_NAME)
            raw = positions[idx]
            gripper_range = self.GRIPPER_CLOSED - self.GRIPPER_OPEN
            gripper_pos = max(0.0, min(1.0, (raw - self.GRIPPER_OPEN) / gripper_range))

        self._current_state = SO101State(
            timestamp=self.get_clock().now().seconds_nanoseconds()[0],
            joint_names=names,
            joint_positions=positions,
            joint_velocities=velocities,
            joint_efforts=efforts,
            gripper_position=gripper_pos,
        )

    def connect(self) -> bool:
        """Mark connection as active."""
        self._connected = True
        return True

    def disconnect(self):
        """Mark connection as inactive."""
        self._connected = False

    def publish_joint_command(self, positions: Dict[str, float]) -> bool:
        """
        Publish joint position command via /joint_commands.

        Args:
            positions: Dictionary of {joint_name: target_position_rad}
        """
        try:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(positions.keys())
            msg.position = list(positions.values())
            self._joint_cmd_pub.publish(msg)
            return True
        except Exception as e:
            self.get_logger().error(f"Failed to publish command: {e}")
            return False

    def validate_joint_positions(self, positions: Dict[str, float]) -> Tuple[bool, str]:
        """
        Validate joint positions against safety limits.

        Returns:
            (valid, error_message)
        """
        for joint, value in positions.items():
            if joint not in self.ALL_JOINT_NAMES:
                return False, f"Unknown joint '{joint}'. Valid: {self.ALL_JOINT_NAMES}"
            if joint in self.JOINT_LIMITS:
                min_val, max_val = self.JOINT_LIMITS[joint]
                if not (min_val <= value <= max_val):
                    return (
                        False,
                        f"Joint {joint} value {value:.3f} out of range "
                        f"[{min_val:.3f}, {max_val:.3f}]",
                    )
        return True, "OK"

    def get_current_state(self) -> Optional[SO101State]:
        """Get current robot state."""
        return self._current_state

    def get_current_positions(self) -> Dict[str, float]:
        """Get current joint positions as a dict, or HOME if no state yet."""
        state = self._current_state
        if state and state.joint_names:
            return dict(zip(state.joint_names, state.joint_positions))
        return dict(self.HOME_POSITION)

    @staticmethod
    def _interpolate_positions(
        start: Dict[str, float],
        end: Dict[str, float],
        num_points: int,
    ) -> list[Dict[str, float]]:
        """Linearly interpolate between start and end joint positions."""
        trajectory = []
        for i in range(num_points):
            t = i / (num_points - 1) if num_points > 1 else 1.0
            point = {}
            for name in end:
                s = start.get(name, 0.0)
                e = end[name]
                point[name] = s + t * (e - s)
            trajectory.append(point)
        return trajectory

    async def publish_arm_trajectory(
        self,
        target_positions: Dict[str, float],
        duration: float = 2.0,
        rate_hz: float = 50.0,
    ) -> bool:
        """
        Smoothly move arm from current position to target by publishing
        interpolated waypoints at the given rate.

        Args:
            target_positions: Target joint positions {name: radians}
            duration: Time to reach target (seconds)
            rate_hz: Waypoint publish rate (Hz)

        Returns:
            True if trajectory was published successfully.
        """
        current = self.get_current_positions()

        # Build full target: current positions with overrides
        full_target = dict(current)
        full_target.update(target_positions)

        num_points = max(2, int(duration * rate_hz))
        trajectory = self._interpolate_positions(current, full_target, num_points)

        interval = 1.0 / rate_hz
        for waypoint in trajectory:
            if not self.publish_joint_command(waypoint):
                return False
            await asyncio.sleep(interval)

        return True

    # ---- Digital Twin Firewall integration ----

    def init_firewall(self, model_path: Optional[str] = None) -> bool:
        """
        Initialize the Digital Twin Firewall with a MuJoCo model.

        Args:
            model_path: Path to MuJoCo MJCF file. If None, tries the default
                        path relative to the rosclaw package specs/ directory.

        Returns:
            True if firewall initialized successfully, False otherwise.
        """
        if model_path is None:
            # Find specs directory relative to this package
            specs_dir = Path(__file__).resolve().parent.parent / "specs"
            if (specs_dir / self.DEFAULT_MODEL_PATH).exists():
                model_path = str(specs_dir / self.DEFAULT_MODEL_PATH)
            else:
                # Fallback: try rosclaw core package
                try:
                    import rosclaw
                    specs_dir = Path(rosclaw.__file__).parent / "specs"
                    model_path = str(specs_dir / self.DEFAULT_MODEL_PATH)
                except ImportError:
                    logger.warning("Model specs not found — firewall disabled")
                    return False

        try:
            from rosclaw.firewall import DigitalTwinFirewall
            self._firewall = DigitalTwinFirewall(
                model_path=model_path,
                joint_limits={
                    mj_name: self.JOINT_LIMITS[ros_name]
                    for ros_name, mj_name in self.ROS2_TO_MUJOCO.items()
                },
            )
            self._firewall_enabled = True
            self.get_logger().info(f"Digital Twin Firewall loaded: {model_path}")
            return True
        except Exception as e:
            self.get_logger().warning(f"Firewall init failed: {e} — running without firewall")
            self._firewall = None
            self._firewall_enabled = False
            return False

    def validate_with_firewall(
        self,
        target_positions: Dict[str, float],
    ) -> Tuple[bool, str]:
        """
        Validate arm positions through the MuJoCo Digital Twin.

        Converts ROS2 joint names to MuJoCo names, builds a trajectory
        point, and runs it through the firewall.

        Returns:
            (is_safe, message)
        """
        if not getattr(self, "_firewall_enabled", False) or self._firewall is None:
            return True, "Firewall not enabled — skipping physics validation"

        from rosclaw.firewall import SafetyLevel

        # Build MuJoCo actuator command array (6 values, in actuator order)
        mj_joints = list(self.ROS2_TO_MUJOCO.values())
        ctrl = np.zeros(len(mj_joints))
        for ros_name, value in target_positions.items():
            if ros_name in self.ROS2_TO_MUJOCO:
                mj_name = self.ROS2_TO_MUJOCO[ros_name]
                idx = mj_joints.index(mj_name)
                if ros_name == self.GRIPPER_JOINT_NAME:
                    # Map servo-space gripper to MuJoCo Jaw range
                    servo_range = self.GRIPPER_CLOSED - self.GRIPPER_OPEN
                    t = (value - self.GRIPPER_OPEN) / servo_range  # 0=open, 1=closed
                    ctrl[idx] = self.MUJOCO_JAW_OPEN + t * (self.MUJOCO_JAW_CLOSED - self.MUJOCO_JAW_OPEN)
                else:
                    ctrl[idx] = value

        result = self._firewall.validate_trajectory(
            trajectory=[ctrl],
            safety_level=SafetyLevel.MODERATE,
        )

        if result.is_safe:
            return True, "Digital Twin: trajectory safe"

        details = "; ".join(result.violation_details) if result.violation_details else "unknown"
        return False, f"Digital Twin BLOCKED: {details}"


# Global bridge and ROS context
_bridge: Optional[SO101ROS2Bridge] = None
_spin_thread: Optional[threading.Thread] = None


def init_ros():
    """Initialize ROS2 context if not already running."""
    if not rclpy.ok():
        rclpy.init()


def shutdown_ros():
    """Shutdown ROS2 context."""
    if rclpy.ok():
        rclpy.shutdown()


def _get_bridge() -> Optional[SO101ROS2Bridge]:
    """Get the global bridge instance (for use by lekiwi package)."""
    return _bridge


# ============ MCP Tools ============


@mcp.tool()
async def connect_so101() -> str:
    """
    Connect to SO-101 arm via ROS2.

    Initializes ROS2 node and starts state monitoring.
    Requires the lekiwi_motor_bridge node to be running with use_so101:=true.
    """
    global _bridge, _spin_thread

    if _bridge is not None:
        return "Already connected to SO-101"

    try:
        init_ros()
        _bridge = SO101ROS2Bridge()

        def spin_node():
            while rclpy.ok() and _bridge:
                rclpy.spin_once(_bridge, timeout_sec=0.1)

        _spin_thread = threading.Thread(target=spin_node, daemon=True)
        _spin_thread.start()

        # Initialize Digital Twin Firewall (non-fatal if unavailable)
        if _bridge.init_firewall():
            return "Connected to SO-101 via ROS2 (Digital Twin Firewall active)"
        return "Connected to SO-101 via ROS2 (no firewall — rosclaw core not installed)"

    except Exception as e:
        return f"Failed to connect: {e}"


@mcp.tool()
async def disconnect_so101() -> str:
    """Disconnect from SO-101 arm."""
    global _bridge, _spin_thread

    if _bridge:
        _bridge.disconnect()
        _bridge.destroy_node()
        _bridge = None
        _spin_thread = None
        return "Disconnected from SO-101"

    return "Not connected"


@mcp.tool()
async def move_arm_to_home(speed: float = 1.0) -> str:
    """
    Move SO-101 arm to home position (all joints at zero).

    This is the safest starting position with the arm upright.

    Args:
        speed: Movement speed scale (0.1 to 1.0)
    """
    if _bridge is None:
        return "Error: Not connected to SO-101"

    if not (0.1 <= speed <= 1.0):
        return "Error: Speed must be between 0.1 and 1.0"

    valid, msg = _bridge.validate_joint_positions(SO101ROS2Bridge.HOME_POSITION)
    if not valid:
        return f"Safety check failed: {msg}"

    safe, fw_msg = _bridge.validate_with_firewall(SO101ROS2Bridge.HOME_POSITION)
    if not safe:
        return fw_msg

    duration = 2.0 / speed
    success = await _bridge.publish_arm_trajectory(
        SO101ROS2Bridge.HOME_POSITION, duration=duration
    )
    if success:
        return "Moved to home position"
    return "Failed to send command"


@mcp.tool()
async def move_arm_joint(joint_name: str, target_position: float, speed: float = 1.0) -> str:
    """
    Move a single arm joint to target position.

    Args:
        joint_name: One of: shoulder_pan, shoulder_lift, elbow_flex,
                    wrist_flex, wrist_roll, gripper
        target_position: Target angle in radians
        speed: Movement speed scale (0.1 to 1.0)
    """
    if _bridge is None:
        return "Error: Not connected to SO-101"

    if joint_name not in SO101ROS2Bridge.ALL_JOINT_NAMES:
        return f"Error: Unknown joint '{joint_name}'. Valid: {SO101ROS2Bridge.ALL_JOINT_NAMES}"

    valid, msg = _bridge.validate_joint_positions({joint_name: target_position})
    if not valid:
        return f"Safety check failed: {msg}"

    if not (0.1 <= speed <= 1.0):
        return "Error: Speed must be between 0.1 and 1.0"

    # Build full target from current state + target override
    positions = _bridge.get_current_positions()
    positions[joint_name] = target_position

    safe, fw_msg = _bridge.validate_with_firewall(positions)
    if not safe:
        return fw_msg

    duration = 2.0 / speed
    success = await _bridge.publish_arm_trajectory(
        {joint_name: target_position}, duration=duration
    )
    if success:
        return f"Moved {joint_name} to {target_position:.3f} rad"
    return "Failed to send command"


@mcp.tool()
async def move_arm_joints(positions: Dict[str, float], speed: float = 1.0) -> str:
    """
    Move multiple arm joints simultaneously.

    Args:
        positions: Dictionary of {joint_name: target_position_rad}
                   e.g. {"shoulder_pan": 0.5, "elbow_flex": -1.0}
        speed: Movement speed scale (0.1 to 1.0)
    """
    if _bridge is None:
        return "Error: Not connected to SO-101"

    valid, msg = _bridge.validate_joint_positions(positions)
    if not valid:
        return f"Safety check failed: {msg}"

    if not (0.1 <= speed <= 1.0):
        return "Error: Speed must be between 0.1 and 1.0"

    safe, fw_msg = _bridge.validate_with_firewall(positions)
    if not safe:
        return fw_msg

    duration = 2.0 / speed
    success = await _bridge.publish_arm_trajectory(positions, duration=duration)
    if success:
        return f"Moved {len(positions)} joints"
    return "Failed to send command"


@mcp.tool()
async def open_gripper() -> str:
    """Open the SO-101 gripper fully."""
    if _bridge is None:
        return "Error: Not connected to SO-101"

    success = _bridge.publish_joint_command({"gripper": SO101ROS2Bridge.GRIPPER_OPEN})
    if success:
        await asyncio.sleep(1.0)
        return "Gripper opened"
    return "Failed to send command"


@mcp.tool()
async def close_gripper() -> str:
    """Close the SO-101 gripper fully."""
    if _bridge is None:
        return "Error: Not connected to SO-101"

    success = _bridge.publish_joint_command({"gripper": SO101ROS2Bridge.GRIPPER_CLOSED})
    if success:
        await asyncio.sleep(1.0)
        return "Gripper closed"
    return "Failed to send command"


@mcp.tool()
async def stop_arm() -> str:
    """Stop arm motion by commanding current positions (hold in place)."""
    if _bridge is None:
        return "Error: Not connected to SO-101"

    state = _bridge.get_current_state()
    if state is None:
        return "Error: No state data — cannot determine current positions"

    positions = dict(zip(state.joint_names, state.joint_positions))
    success = _bridge.publish_joint_command(positions)
    if success:
        return "Arm holding current position"
    return "Failed to send stop command"


@mcp.tool()
async def get_arm_state() -> str:
    """
    Get current SO-101 arm state.

    Returns joint positions (radians) and gripper state.
    """
    if _bridge is None:
        return "Error: Not connected to SO-101"

    state = _bridge.get_current_state()
    if state is None:
        return "No state data available (waiting for /joint_states)"

    joint_info = []
    for name, pos in zip(state.joint_names, state.joint_positions):
        limits = SO101ROS2Bridge.JOINT_LIMITS.get(name, (0, 0))
        joint_info.append(f"  {name}: {pos:.4f} rad  (limits: {limits[0]:.3f} to {limits[1]:.3f})")

    return (
        f"SO-101 Arm State (t={state.timestamp}):\n"
        + "\n".join(joint_info)
        + f"\n  Gripper: {state.gripper_position * 100:.0f}% closed"
    )


# ============ MCP Resources ============


@mcp.resource("so101://status")
async def get_so101_status() -> str:
    """Get SO-101 arm current status — joint positions and gripper state."""
    if _bridge is None:
        return "Not connected to SO-101"

    state = _bridge.get_current_state()
    if state is None:
        return "No state data available"

    joint_info = []
    for name, pos in zip(state.joint_names, state.joint_positions):
        joint_info.append(f"    {name}: {pos:.4f} rad")

    return (
        f"SO-101 Arm Status:\n"
        f"  Timestamp: {state.timestamp}\n\n"
        f"  Joint Positions:\n"
        + "\n".join(joint_info)
        + f"\n\n  Gripper: {state.gripper_position * 100:.1f}% closed"
    )


@mcp.resource("so101://joints")
async def get_so101_joint_limits() -> str:
    """Get SO-101 joint limits information."""
    info = ["SO-101 Joint Limits:", "=" * 50]

    for joint in SO101ROS2Bridge.ALL_JOINT_NAMES:
        min_val, max_val = SO101ROS2Bridge.JOINT_LIMITS[joint]
        info.append(f"  {joint}:")
        info.append(f"    Position: [{min_val:.3f}, {max_val:.3f}] rad")
        info.append(f"    Velocity: {SO101ROS2Bridge.MAX_VELOCITY} rad/s")

    return "\n".join(info)


@mcp.resource("so101://connection")
async def get_so101_connection_status() -> str:
    """Get ROS2 connection status."""
    if _bridge and _bridge._connected:
        return "Connected to SO-101 via ROS2"
    return "Disconnected"


if __name__ == "__main__":
    mcp.run(transport="stdio")
