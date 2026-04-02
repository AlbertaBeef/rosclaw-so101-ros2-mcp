# rosclaw-so101-ros2-mcp

ROSClaw MCP Server for **SO-101 Robotic Arm** via ROS2.

Part of the [ROSClaw](https://github.com/ros-claw) Embodied Intelligence Operating System.

## Overview

This MCP server enables LLM agents to control an SO-101 6-DOF robotic arm through the Model Context Protocol. It communicates via ROS2 topics with the `lekiwi_motor_bridge` node which handles Feetech STS3215 servo communication.

```
LLM Agent  ──MCP──►  rosclaw-so101-ros2-mcp  ──ROS2──►  lekiwi_motor_bridge  ──Serial──►  SO-101
```

## Hardware

| Field | Value |
|-------|-------|
| Robot | SO-101 (6-DOF arm + gripper) |
| Servos | Feetech STS3215 x6 (motor IDs 1-6) |
| Protocol | ROS2 via lekiwi_motor_bridge |
| Topics | `/joint_states` (in), `/joint_commands` (out) |

## Installation

```bash
source /opt/ros/humble/setup.bash
pip install -e .
```

## Prerequisites

The `lekiwi_motor_bridge` node from the `lekiwi_hw_interface` package must be running:

```bash
ros2 run lekiwi_hw_interface lekiwi_motor_bridge --ros-args \
  -p port:=/dev/ttyACM0 \
  -p use_so101:=true
```

## Run as MCP Server

```bash
source /opt/ros/humble/setup.bash
python src/so101_mcp_server.py
```

## Available Tools

| Tool | Description |
|------|-------------|
| `connect_so101` | Connect to SO-101 via ROS2 |
| `disconnect_so101` | Disconnect from SO-101 |
| `move_arm_to_home` | Move all joints to zero (upright) |
| `move_arm_joint` | Move a single joint to target position |
| `move_arm_joints` | Move multiple joints simultaneously |
| `open_gripper` | Open gripper fully |
| `close_gripper` | Close gripper fully |
| `stop_arm` | Hold current position |
| `get_arm_state` | Get joint positions and gripper state |

## Available Resources

| Resource | Description |
|----------|-------------|
| `so101://status` | Joint positions and gripper state |
| `so101://joints` | Joint limits reference |
| `so101://connection` | ROS2 connection status |

## Joint Reference

| Joint | Range (rad) | Motor ID |
|-------|-------------|----------|
| shoulder_pan | -2.055 to +2.058 | 1 |
| shoulder_lift | -2.018 to +2.018 | 2 |
| elbow_flex | -1.653 to +1.654 | 3 |
| wrist_flex | -1.786 to +1.790 | 4 |
| wrist_roll | -3.194 to +4.120 | 5 |
| gripper | -0.175 to +1.745 | 6 |

## License

MIT License

## Part of ROSClaw

This package is also used by [rosclaw-lekiwi-ros2-mcp](https://github.com/ros-claw/rosclaw-lekiwi-ros2-mcp) for combined LeKiwi base + SO-101 arm control.
