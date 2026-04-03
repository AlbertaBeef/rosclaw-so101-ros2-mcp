"""
ROSClaw SO-101 Digital Twin Viewer

Live MuJoCo visualization that mirrors the real SO-101 arm's joint states.
Subscribes to /joint_states and updates the MuJoCo model in real-time.

Uses the passive viewer mode — no physics simulation, just visualization.
Joint positions are set directly from ROS2 feedback.

Usage:
    source ~/rosclaw-venv/bin/activate
    source /opt/ros/jazzy/setup.bash
    python3 so101_digital_twin_viewer.py
"""

import threading
from pathlib import Path

import mujoco
import mujoco.viewer
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


# ROS2 joint name -> MuJoCo joint name mapping
ROS2_TO_MUJOCO_JOINT = {
    "shoulder_pan": "Rotation",
    "shoulder_lift": "Pitch",
    "elbow_flex": "Elbow",
    "wrist_flex": "Wrist_Pitch",
    "wrist_roll": "Wrist_Roll",
    "gripper": "Jaw",
}

# Gripper mapping constants
# MuJoCo Jaw joint range (SO-100 mesh geometry)
MUJOCO_JAW_CLOSED = 0.0
MUJOCO_JAW_OPEN = 0.6

# SO-101 servo-space gripper limits
SERVO_GRIPPER_OPEN = -0.175
SERVO_GRIPPER_CLOSED = 1.745


class DigitalTwinViewer(Node):
    """ROS2 node that feeds joint states into a live MuJoCo passive viewer."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData):
        super().__init__("digital_twin_viewer")
        self.model = model
        self.data = data
        self._lock = threading.Lock()

        # Build joint index lookup: mujoco_name -> qpos index
        self._joint_qpos_idx = {}
        for i in range(model.njnt):
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i)
            if name:
                joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
                self._joint_qpos_idx[name] = model.jnt_qposadr[joint_id]

        self.get_logger().info(
            f"Digital Twin Viewer initialized — tracking {len(self._joint_qpos_idx)} joints"
        )

        # Subscribe to joint states
        self.create_subscription(JointState, "/joint_states", self._joint_state_cb, 10)

    def _joint_state_cb(self, msg: JointState):
        """Update MuJoCo qpos with real robot joint positions."""
        with self._lock:
            for i, ros_name in enumerate(msg.name):
                if i >= len(msg.position):
                    break
                pos = msg.position[i]

                if ros_name in ROS2_TO_MUJOCO_JOINT:
                    mj_name = ROS2_TO_MUJOCO_JOINT[ros_name]
                    if mj_name in self._joint_qpos_idx:
                        if ros_name == "gripper":
                            # Map servo-space gripper to MuJoCo Jaw range
                            servo_range = SERVO_GRIPPER_CLOSED - SERVO_GRIPPER_OPEN
                            t = (pos - SERVO_GRIPPER_OPEN) / servo_range
                            t = max(0.0, min(1.0, t))
                            pos = MUJOCO_JAW_OPEN + t * (MUJOCO_JAW_CLOSED - MUJOCO_JAW_OPEN)
                        self.data.qpos[self._joint_qpos_idx[mj_name]] = pos


def main():
    # Determine model path — look in this package's specs/ first
    specs_dir = Path(__file__).resolve().parent.parent / "specs"
    model_path = str(specs_dir / "so101_scene.xml")
    if not Path(model_path).exists():
        model_path = "so101_scene.xml"

    print(f"Loading MuJoCo model: {model_path}")
    model = mujoco.MjModel.from_xml_path(model_path)
    data = mujoco.MjData(model)

    # Run mj_forward once to initialize derived quantities
    mujoco.mj_forward(model, data)

    # Initialize ROS2
    rclpy.init()
    viewer_node = DigitalTwinViewer(model, data)

    # Spin ROS2 in background thread
    def spin_ros():
        while rclpy.ok():
            rclpy.spin_once(viewer_node, timeout_sec=0.02)

    ros_thread = threading.Thread(target=spin_ros, daemon=True)
    ros_thread.start()

    print("Digital Twin Viewer running — mirrors real robot joint states")
    print("Close the viewer window to exit")

    # Launch passive viewer — no physics stepping, just renders current qpos
    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            with viewer_node._lock:
                mujoco.mj_kinematics(model, data)
            viewer.sync()

    # Cleanup
    viewer_node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
