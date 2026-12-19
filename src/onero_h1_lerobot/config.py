"""Configuration for the Onero H1 LeRobot adapter."""

from __future__ import annotations

import os
from dataclasses import dataclass, field

from .compat import RobotConfig

DEFAULT_LEFT_ARM_JOINTS = tuple(f"joint{i}-l" for i in range(1, 8))
DEFAULT_RIGHT_ARM_JOINTS = tuple(f"joint{i}-r" for i in range(1, 8))
DEFAULT_LEFT_ARM_LIMITS = (
    (-3.14, 1.05),
    (-0.44, 3.58),
    (-2.76, 2.76),
    (-1.946, 1.946),
    (-2.234, 2.234),
    (-2.094, 2.094),
    (-2.87, 2.87),
)
DEFAULT_RIGHT_ARM_LIMITS = (
    (-1.05, 3.14),
    (-3.58, 0.44),
    (-2.76, 2.76),
    (-1.946, 1.946),
    (-2.234, 2.234),
    (-2.094, 2.094),
    (-2.87, 2.87),
)
DEFAULT_CAMERA_TOPICS = {
    "head": "/head/camera/rgb",
    "head_depth_rgb": "/head2/camera/rgb",
    "left": "/left/camera/rgb",
    "right": "/right/camera/rgb",
}
DEFAULT_CAMERA_SHAPES = {
    "head": (480, 640, 3),
    "head_depth_rgb": (480, 640, 3),
    "left": (480, 640, 3),
    "right": (480, 640, 3),
}


@dataclass(kw_only=True)
class OneroH1Config(RobotConfig):
    """Runtime configuration for :class:`OneroH1Robot`.

    The defaults follow the API topics documented in this repository. All joint
    names and topic names are configurable because production robots often ship
    with URDF or launch-file naming differences.
    """

    # ROS node/runtime
    ros_node_name: str = "onero_h1_lerobot"
    ros_namespace: str = ""
    auto_init_rclpy: bool = True
    shutdown_rclpy_on_disconnect: bool = False
    executor_threads: int = 2
    connect_timeout_s: float = 5.0

    # Leader arm bridge: automatically start `arm_record_node` on connect.
    # Requires the robot_ws deployment (devices + /usr/local/bin/arm_record_node).
    auto_start_arm_node: bool = True
    arm_node_executable: str = "arm_record_node"

    # Leader arm startup mode:
    # - "record": passive, start normally (leader directly controls the follower)
    # - "teleop": active, remap the leader's /record_data so LeRobot is the only
    #   publisher of the follower command topic.
    arm_node_mode: str = field(
        default_factory=lambda: os.environ.get("ONERO_H1_ARM_NODE_MODE", "record")
    )

    # Teleop state handshake: 20 = enter teleop. Exit does not send a "back"
    # command, so the arms keep their current pose. Active leader mode remaps
    # the leader's /joystick_info to /leader/joystick_info, so the handshake is
    # published to both topics (leader + follower); passive mode uses only
    # /joystick_info. When joystick_passthrough is enabled this topic is also
    # the incoming stream for lift/base/reset codes.
    teleop_mode_control: bool = True
    teleop_mode_topic: str = field(
        default_factory=lambda: os.environ.get(
            "ONERO_H1_LEADER_JOYSTICK_TOPIC", "/joystick_info"
        )
    )
    teleop_mode_enter_value: int = 20
    # Seconds to wait after the ``20`` handshake before the control loop starts,
    # giving the arms time to enter teleop mode (replaces the old Enter prompt).
    teleop_ready_delay_s: float = 3.0
    auto_enter_teleop: bool = field(
        default_factory=lambda: os.environ.get("ONERO_H1_AUTO_TELEOP", "0").lower()
        in ("1", "true", "yes")
    )

    # Robot modules included in observations/actions
    use_left_arm: bool = True
    use_right_arm: bool = True
    # Canonical policy schema: 14 arm positions + 2 grippers (16 scalars),
    # ordered left joints 1..7, left gripper, right joints 1..7, right gripper.
    # Extra channels (velocity, lift, head, base) are rejected by feature_layout.
    use_arm_velocity_action: bool = False
    use_lift: bool = False
    use_lift_action: bool = False
    use_head: bool = False
    use_base_observation: bool = False
    use_base_velocity_action: bool = False
    use_battery_observation: bool = False
    use_bumper_observation: bool = False

    # Gripper (observation) — from /left_gripper_state, /right_gripper_state (UInt8 0-255)
    use_gripper: bool = True
    left_gripper_state_topic: str = "/left_gripper_state"
    right_gripper_state_topic: str = "/right_gripper_state"

    # Gripper command (action) — published via /joystick_info (Int32)
    # Encoding: left  = int(pos * 100 + 100), right = int(pos * 100 + 200)
    # Matches onero-local-backend's onero-h-c11 gripper protocol.
    gripper_command_topic: str = "/joystick_info"

    # Gripper pose (observation) — from /left_pose, /right_pose (PoseWithCovarianceStamped)
    # Used for computing .diff_pos (spatial delta between frames)
    use_gripper_pose: bool = False
    left_gripper_pose_topic: str = "/left_pose"
    right_gripper_pose_topic: str = "/right_pose"

    # Effort (observation) — read from /left_joint_states, /right_joint_states effort field
    use_arm_effort: bool = False

    # Observation diff (computed locally) — frame-to-frame joint position delta
    use_observation_diff: bool = False

    # Action diff (computed locally) — frame-to-frame action position delta
    use_action_diff: bool = True

    # Fixed 16-channel arm/gripper schema; kept explicit for SOP CLI compatibility.
    policy_feature_layout: str = "interleaved"

    # Whether to publish control commands to the robot.
    # Recording enables this by default; use --passive for passive recording.
    send_action: bool = field(
        default_factory=lambda: os.environ.get("ONERO_H1_SEND_ACTION", "0").lower()
        in ("1", "true", "yes")
    )

    # Whether to publish gripper commands via /joystick_info (Int32) when
    # send_action is True. Standard path: send_action publishes the gripper
    # from the teleop action, at the control-loop rate.
    send_gripper_action: bool = True

    # Active homogeneous teleop only: keep the latest non-gripper Int32 code
    # from the remapped leader stream (teleop_mode_topic) and publish it from
    # send_action on the follower command topic, only when it changes.
    joystick_passthrough: bool = field(
        default_factory=lambda: os.environ.get(
            "ONERO_H1_JOYSTICK_PASSTHROUGH", "0"
        ).lower()
        in ("1", "true", "yes")
    )

    # Optional output filtering. Native LeRobot keeps ownership of action
    # chunking/RTC; this filter runs once per published position command.
    action_filter: str = "none"
    action_filter_fps: float = 30.0
    kalman_filter_grippers: bool = False
    kalman_process_variance: float = 0.5
    kalman_threshold: float = 0.075
    kalman_jump_variance: float = 15.0

    # Camera configuration. Keys become LeRobot image feature names.
    use_cameras: bool = True
    camera_names: tuple[str, ...] = ("head", "left", "right")
    camera_topics: dict[str, str] = field(default_factory=lambda: dict(DEFAULT_CAMERA_TOPICS))
    camera_shapes: dict[str, tuple[int, int, int]] = field(
        default_factory=lambda: dict(DEFAULT_CAMERA_SHAPES)
    )
    resize_camera_images: bool = True
    fill_missing_images: bool = True
    # Deployment opt-in: reject missing/stale feedback and camera geometry that
    # would stretch the received frame. The guarded PI05 CLI enables this.
    require_ready_observations: bool = False
    # Each camera keeps only the latest compressed ROS frame in the adapter and
    # decodes every received frame asynchronously (no rate cap).
    # Image decode backend: "auto" (CUDA when available, else CPU), "cuda"
    # (also falls back to CPU if CUDA is unavailable/broken), or "cpu".
    camera_decode_device: str = "auto"
    camera_subscription_depth: int = 10
    camera_warmup_frames: int = 5

    # ROS topics from the current SDK documentation
    joint_states_topic: str = "/joint_states"
    left_arm_state_topic: str = "/left_joint_states"
    right_arm_state_topic: str = "/right_joint_states"
    head_state_topic: str = "/head/joint_states"
    odom_topic: str = "/agv/odom"
    front_bumper_topic: str = "/front_bumper"
    battery_topic: str = "/battery/state"

    arm_command_mode: str = "record_data"
    record_data_topic: str = "/record_data"
    record_data_max_velocity_radps: float = 6.0
    record_data_velocity_alpha: float = 0.25
    record_data_apply_delta_limit: bool = False
    record_data_use_fixed_joint7_velocity: bool = True
    record_data_left_joint7_velocity: float = 0.0001
    record_data_right_joint7_velocity: float = 0.01
    left_arm_movej_topic: str = "/left_arm/movej"
    right_arm_movej_topic: str = "/right_arm/movej"
    arm_movej_speed_scale: float | None = 1.0
    arm_movej_publish_hz: float = 5.0
    arm_movej_min_delta_rad: float = 0.03
    left_arm_joint_names: tuple[str, ...] = DEFAULT_LEFT_ARM_JOINTS
    right_arm_joint_names: tuple[str, ...] = DEFAULT_RIGHT_ARM_JOINTS
    left_arm_position_limits: tuple[tuple[float, float], ...] = DEFAULT_LEFT_ARM_LIMITS
    right_arm_position_limits: tuple[tuple[float, float], ...] = DEFAULT_RIGHT_ARM_LIMITS
    require_complete_arm_action: bool = True

    lift_state_topic: str = "/lift/joint_states"
    lift_command_topic: str = "/lift/joint_states/update"
    lift_joint_name: str = "lift_joint"
    lift_command_velocity_rpm: float | None = 300.0

    head_command_topic: str = "/head/joint_states/update"
    head_pitch_joint_name: str = "head_pitch_joint"
    head_yaw_joint_name: str = "head_yaw_joint"

    base_velocity_topic: str = "/cmd_vel"
    stop_base_on_disconnect: bool = True

    # Safety defaults from the H1 SDK docs. Values are in SI units/radians.
    enable_safety: bool = True
    max_arm_delta_rad: float = 0.20
    max_lift_delta_m: float = 0.05
    max_head_delta_rad: float = 0.10
    max_base_vx_mps: float = 0.30
    max_base_vy_mps: float = 0.0
    max_base_wz_radps: float = 0.50

    # Observation behavior
    stale_observation_s: float = 2.0
    include_staleness_flags: bool = False

    @property
    def left_action_keys(self) -> tuple[str, ...]:
        return tuple(f"left_arm.{name}.pos" for name in self.left_arm_joint_names)

    @property
    def right_action_keys(self) -> tuple[str, ...]:
        return tuple(f"right_arm.{name}.pos" for name in self.right_arm_joint_names)


if hasattr(RobotConfig, "register_subclass"):
    OneroH1Config = RobotConfig.register_subclass("onero_h1")(OneroH1Config)
