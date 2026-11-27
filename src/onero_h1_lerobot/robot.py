"""LeRobot Robot implementation for Onero H1 / SwitchBot H1."""

from __future__ import annotations

import logging
import math
import time
from typing import Any

import numpy as np

from .action_filter import ActionFilter
from .arm_node import ArmNodeLauncher, resolve_remaps
from .compat import Robot, RobotAction, RobotObservation
from .config import OneroH1Config
from .feature_layout import (
    export_policy_features,
    make_policy_feature_map,
    policy_action_to_hardware,
)
from .ros_client import H1RosClient
from .safety import ActionLimiter
from .utils import normalize_action_dict, now_monotonic

_logger = logging.getLogger("onero_h1.robot")


class OneroH1Robot(Robot):
    """LeRobot-compatible wrapper around the Onero H1 ROS2 SDK.

    This class exposes the documented H1 ROS2 topics as LeRobot's standard
    ``connect/get_observation/send_action/disconnect`` interface.
    """

    config_class = OneroH1Config
    name = "onero_h1"

    def __init__(self, config: OneroH1Config):
        super().__init__(config)
        self.config = config
        self._policy_feature_map = make_policy_feature_map(config)
        self.client: H1RosClient | None = None
        self._limiter = ActionLimiter(config)
        self._action_filter = ActionFilter(config)
        if config.require_ready_observations:
            if config.fill_missing_images:
                raise ValueError("require_ready_observations requires fill_missing_images=false")
            if not math.isfinite(config.stale_observation_s) or config.stale_observation_s <= 0:
                raise ValueError("stale_observation_s must be finite and positive")
        self._arm_node_launcher: ArmNodeLauncher | None = None
        self._teleop_mode_active = False
        self.cameras = {name: None for name in config.camera_names} if config.use_cameras else {}
        self._last_arm_movej_positions: dict[str, list[float]] = {}
        self._last_arm_movej_time: dict[str, float] = {}
        self._last_record_data_positions: dict[str, list[float]] = {}
        self._last_record_data_time: dict[str, float] = {}
        self._last_record_data_velocities: dict[str, list[float]] = {}

        # Cached observation positions for diff computation
        self._cached_obs_positions: dict[str, float] = {}
        self._cached_obs_time: float = 0.0
        # Cached gripper poses for diff_pos computation
        self._cached_gripper_poses: dict[str, Any] | None = None

    @property
    def is_connected(self) -> bool:
        return self.client is not None and self.client.is_connected

    @property
    def is_calibrated(self) -> bool:
        # H1 calibration is handled by ROS-side drivers/controllers. This adapter
        # does not manage motor zeroing or intrinsic calibration.
        return True

    def calibrate(self) -> None:
        return None

    def configure(self) -> None:
        return None

    @property
    def action_feature_names(self) -> tuple[str, ...]:
        return tuple(self._policy_feature_map)

    @property
    def observation_features(self) -> dict:
        features: dict[str, type | tuple[int, int, int]] = {}

        if self.config.use_left_arm:
            for joint in self.config.left_arm_joint_names:
                features[f"left_arm.{joint}.pos"] = float
        if self.config.use_right_arm:
            for joint in self.config.right_arm_joint_names:
                features[f"right_arm.{joint}.pos"] = float
        if self.config.use_gripper:
            features["left_gripper.pos"] = float
            features["right_gripper.pos"] = float
        if self.config.use_lift:
            features["lift.pos"] = float
        if self.config.use_head:
            features["head.pitch.pos"] = float
            features["head.yaw.pos"] = float
        if self.config.use_base_observation:
            for key in ["base.x", "base.y", "base.yaw", "base.vx", "base.vy", "base.wz"]:
                features[key] = float
        if self.config.use_battery_observation:
            for key in ["battery.voltage", "battery.current", "battery.percentage"]:
                features[key] = float
        if self.config.use_bumper_observation:
            features["front_bumper.pressed"] = float

        # Effort (observation)
        if self.config.use_arm_effort:
            for joint in self.config.left_arm_joint_names:
                features[f"left_arm.{joint}.effort"] = float
            for joint in self.config.right_arm_joint_names:
                features[f"right_arm.{joint}.effort"] = float

        # Observation diff (frame-to-frame joint position delta)
        if self.config.use_observation_diff:
            for joint in self.config.left_arm_joint_names:
                features[f"left_arm.{joint}.diff"] = float
            for joint in self.config.right_arm_joint_names:
                features[f"right_arm.{joint}.diff"] = float
            if self.config.use_gripper:
                features["left_gripper.diff"] = float
                features["right_gripper.diff"] = float
            if self.config.use_lift:
                features["lift.diff"] = float

        # Gripper pose diff (spatial delta between frames)
        if self.config.use_gripper_pose:
            for prefix in ("left_gripper", "right_gripper"):
                for key in ("x", "y", "z", "x_vel", "y_vel", "z_vel", "pitch", "roll", "yaw"):
                    features[f"{prefix}.{key}.diff_pos"] = float

        if self.config.include_staleness_flags:
            for key in ["joint_states", "lift", "odom", "battery", "front_bumper"]:
                features[f"status.{key}.stale"] = float
            if self.config.use_cameras:
                for camera_name in self.config.camera_names:
                    features[f"status.camera.{camera_name}.stale"] = float

        if self.config.use_cameras:
            for camera_name in self.config.camera_names:
                shape = self.config.camera_shapes.get(camera_name)
                if shape is not None:
                    features[camera_name] = shape

        return export_policy_features(features, self._policy_feature_map)

    @property
    def action_features(self) -> dict:
        return {name: float for name in self.action_feature_names}

    def connect(self, calibrate: bool = True) -> None:
        if self.is_connected:
            return
        _logger.info("OneroH1Robot connecting...")
        self._action_filter.reset()
        if self.config.auto_start_arm_node:
            remaps = resolve_remaps(self.config.arm_node_mode)
            self._arm_node_launcher = ArmNodeLauncher(
                self.config.arm_node_executable,
                remaps=remaps,
            )
            self._arm_node_launcher.start()
        self.client = H1RosClient(self.config)
        try:
            self.client.connect()
            ready = self.client.wait_for_first_observation(self.config.connect_timeout_s)
            if self.config.require_ready_observations and not ready:
                raise TimeoutError("Required robot feedback and decoded cameras are not ready")
            if self.config.use_cameras and not ready:
                _logger.warning(
                    "Camera warm-up timed out (%.1fs). Missing camera frames will be filled with zeros. "
                    "Use --no-cameras if no cameras are available.",
                    self.config.connect_timeout_s,
                )
            _logger.info("OneroH1Robot connected (cameras ready=%s)", ready)
            if calibrate and not self.is_calibrated:
                self.calibrate()
            if self.config.auto_enter_teleop:
                self.enter_teleop_mode()
        except BaseException:
            # Do not leave the leader arm node or ROS client running when a
            # startup step fails or the operator presses Ctrl+C at the prompt.
            self.disconnect()
            raise

    def _require_connected(self) -> H1RosClient:
        if not self.is_connected or self.client is None:
            raise ConnectionError(f"{self} is not connected")
        return self.client

    def _is_stale(self, stamps: dict[str, float], key: str, now: float) -> float:
        stamp = stamps.get(key)
        if stamp is None:
            return 1.0
        return 1.0 if now - stamp > self.config.stale_observation_s else 0.0

    def _scalar_observation_from_snapshot(self, snap: dict[str, Any]) -> dict[str, float]:
        joint_pos: dict[str, float] = snap["joint_pos"]
        base: dict[str, float] = snap["base"]
        battery: dict[str, float] = snap["battery"]
        now = float(snap.get("time", now_monotonic()))
        stamps: dict[str, float] = snap["stamps"]

        obs: dict[str, float] = {}
        if self.config.use_left_arm:
            for joint in self.config.left_arm_joint_names:
                obs[f"left_arm.{joint}.pos"] = float(joint_pos.get(joint, 0.0))
        if self.config.use_right_arm:
            for joint in self.config.right_arm_joint_names:
                obs[f"right_arm.{joint}.pos"] = float(joint_pos.get(joint, 0.0))
        if self.config.use_gripper:
            obs["left_gripper.pos"] = float(snap.get("left_gripper_state", 0.0))
            obs["right_gripper.pos"] = float(snap.get("right_gripper_state", 0.0))
        if self.config.use_lift:
            obs["lift.pos"] = float(joint_pos.get(self.config.lift_joint_name, 0.0))
        if self.config.use_head:
            obs["head.pitch.pos"] = float(joint_pos.get(self.config.head_pitch_joint_name, 0.0))
            obs["head.yaw.pos"] = float(joint_pos.get(self.config.head_yaw_joint_name, 0.0))
        if self.config.use_base_observation:
            for key in ["base.x", "base.y", "base.yaw", "base.vx", "base.vy", "base.wz"]:
                obs[key] = float(base.get(key, 0.0))
        if self.config.use_battery_observation:
            for key in ["battery.voltage", "battery.current", "battery.percentage"]:
                obs[key] = float(battery.get(key, 0.0))
        if self.config.use_bumper_observation:
            obs["front_bumper.pressed"] = 1.0 if snap.get("front_bumper") else 0.0

        # Effort
        if self.config.use_arm_effort:
            arm_effort: dict[str, float] = snap.get("arm_effort", {})
            for joint in self.config.left_arm_joint_names:
                obs[f"left_arm.{joint}.effort"] = float(arm_effort.get(joint, 0.0))
            for joint in self.config.right_arm_joint_names:
                obs[f"right_arm.{joint}.effort"] = float(arm_effort.get(joint, 0.0))

        if self.config.include_staleness_flags:
            for key in ["joint_states", "lift", "odom", "battery", "front_bumper"]:
                obs[f"status.{key}.stale"] = self._is_stale(stamps, key, now)
            if self.config.use_cameras:
                for camera_name in self.config.camera_names:
                    obs[f"status.camera.{camera_name}.stale"] = self._is_stale(
                        stamps, f"camera.{camera_name}", now
                    )

        return obs

    def _compute_observation_diff(self, obs: dict[str, float]) -> dict[str, float]:
        """Compute frame-to-frame joint position deltas (diff)."""
        diff: dict[str, float] = {}
        now = now_monotonic()
        dt = max(now - self._cached_obs_time, 1e-6)

        if self.config.use_left_arm:
            for joint in self.config.left_arm_joint_names:
                key = f"left_arm.{joint}.pos"
                cur = obs.get(key, 0.0)
                prev = self._cached_obs_positions.get(key, cur)
                diff[f"left_arm.{joint}.diff"] = (cur - prev) / dt
        if self.config.use_right_arm:
            for joint in self.config.right_arm_joint_names:
                key = f"right_arm.{joint}.pos"
                cur = obs.get(key, 0.0)
                prev = self._cached_obs_positions.get(key, cur)
                diff[f"right_arm.{joint}.diff"] = (cur - prev) / dt
        if self.config.use_gripper:
            for gripper in ("left_gripper", "right_gripper"):
                key = f"{gripper}.pos"
                cur = obs.get(key, 0.0)
                prev = self._cached_obs_positions.get(key, cur)
                diff[f"{gripper}.diff"] = (cur - prev) / dt
        if self.config.use_lift:
            key = "lift.pos"
            cur = obs.get(key, 0.0)
            prev = self._cached_obs_positions.get(key, cur)
            diff["lift.diff"] = (cur - prev) / dt

        # Update cache
        for key, value in obs.items():
            if key.endswith(".pos"):
                self._cached_obs_positions[key] = value
        self._cached_obs_time = now

        return diff

    def _compute_gripper_diff_pos(self, snap: dict[str, Any]) -> dict[str, float]:
        """Compute gripper spatial pose deltas between frames.

        Aligned with onero-local-backend (onero-h-c11) diff_pos semantics:
        - x / y / z  → raw position values (NOT deltas)
        - x_vel / y_vel / z_vel  → (new - old) / dt  (velocity)
        - pitch / roll / yaw  → (new - old) / dt  (velocity, NOT deltas)
        """
        _DIFF_POS_KEYS = ("x", "y", "z", "x_vel", "y_vel", "z_vel", "pitch", "roll", "yaw")
        result: dict[str, float] = {}
        left_pose = snap.get("left_gripper_pose")
        right_pose = snap.get("right_gripper_pose")

        if left_pose is None or right_pose is None:
            for prefix in ("left_gripper", "right_gripper"):
                for key in _DIFF_POS_KEYS:
                    result[f"{prefix}.{key}.diff_pos"] = 0.0
            return result

        now = float(snap.get("time", now_monotonic()))
        if self._cached_gripper_poses is not None:
            dt = max(now - self._cached_gripper_poses["time"], 1e-6)
            for prefix, new_pose in (("left_gripper", left_pose), ("right_gripper", right_pose)):
                old_pose = self._cached_gripper_poses[prefix]
                # x / y / z: raw position (matching onero-local-backend)
                result[f"{prefix}.x.diff_pos"] = float(new_pose[0])
                result[f"{prefix}.y.diff_pos"] = float(new_pose[1])
                result[f"{prefix}.z.diff_pos"] = float(new_pose[2])
                # velocity keys: (new - old) / dt
                result[f"{prefix}.x_vel.diff_pos"] = (new_pose[0] - old_pose[0]) / dt
                result[f"{prefix}.y_vel.diff_pos"] = (new_pose[1] - old_pose[1]) / dt
                result[f"{prefix}.z_vel.diff_pos"] = (new_pose[2] - old_pose[2]) / dt
                # pitch / roll / yaw: velocity (matching onero-local-backend)
                # pose format: [x, y, z, roll, pitch, yaw]
                result[f"{prefix}.pitch.diff_pos"] = (new_pose[4] - old_pose[4]) / dt
                result[f"{prefix}.roll.diff_pos"] = (new_pose[3] - old_pose[3]) / dt
                result[f"{prefix}.yaw.diff_pos"] = (new_pose[5] - old_pose[5]) / dt
        else:
            for prefix in ("left_gripper", "right_gripper"):
                for key in _DIFF_POS_KEYS:
                    result[f"{prefix}.{key}.diff_pos"] = 0.0

        self._cached_gripper_poses = {
            "left_gripper": list(left_pose),
            "right_gripper": list(right_pose),
            "time": now,
        }
        return result

    def get_observation(self) -> RobotObservation:
        client = self._require_connected()
        snap = client.snapshot()
        self._validate_snapshot(snap)
        obs: dict[str, Any] = self._scalar_observation_from_snapshot(snap)

        if self.config.use_observation_diff:
            obs.update(self._compute_observation_diff(obs))

        if self.config.use_gripper_pose:
            obs.update(self._compute_gripper_diff_pos(snap))

        if self.config.use_cameras:
            images: dict[str, np.ndarray] = snap["images"]
            for camera_name in self.config.camera_names:
                if camera_name in images:
                    image = images[camera_name]
                    if self.config.require_ready_observations and (
                        not isinstance(image, np.ndarray) or image.dtype != np.uint8
                        or image.shape != tuple(self.config.camera_shapes[camera_name])
                    ):
                        raise ValueError(f"Invalid RGB camera observation: {camera_name}")
                    obs[camera_name] = image
                    continue
                if self.config.require_ready_observations:
                    raise TimeoutError(f"Missing decoded camera: {camera_name}")
                if self.config.fill_missing_images:
                    shape = self.config.camera_shapes[camera_name]
                    obs[camera_name] = np.zeros(shape, dtype=np.uint8)

        return export_policy_features(obs, self._policy_feature_map)

    def _validate_snapshot(self, snap: dict[str, Any]) -> None:
        if not self.config.require_ready_observations:
            return
        now = now_monotonic()
        required = list(self._require_connected()._required_warmup_keys())
        if self.config.use_cameras:
            required.extend(f"camera.{name}.decoded" for name in self.config.camera_names)
        stamps = snap.get("stamps", {})
        for key in required:
            stamp = stamps.get(key)
            if (
                stamp is None or not math.isfinite(stamp) or stamp > now
                or now - stamp > self.config.stale_observation_s
            ):
                raise TimeoutError(f"Missing or stale observation: {key}")
        joint_positions = snap.get("joint_pos", {})
        names = (
            *(self.config.left_arm_joint_names if self.config.use_left_arm else ()),
            *(self.config.right_arm_joint_names if self.config.use_right_arm else ()),
        )
        if any(name not in joint_positions or not math.isfinite(joint_positions[name]) for name in names):
            raise ValueError("Observation contains missing or non-finite arm positions")
        if self.config.use_gripper:
            for key in ("left_gripper_state", "right_gripper_state"):
                if not math.isfinite(snap[key]) or not 0 <= snap[key] <= 1:
                    raise ValueError(f"Invalid gripper observation: {key}")

    def _arm_positions_from_action(
        self,
        action: dict[str, float],
        observation: dict[str, float],
        side: str,
        joint_names: tuple[str, ...],
    ) -> list[float] | None:
        prefix = f"{side}_arm"
        values: list[float] = []
        missing: list[str] = []
        for joint in joint_names:
            key = f"{prefix}.{joint}.pos"
            if key in action:
                values.append(float(action[key]))
            elif not self.config.require_complete_arm_action and key in observation:
                values.append(float(observation[key]))
            else:
                missing.append(key)

        if missing:
            return None
        return values

    def _arm_velocities_from_action(
        self,
        action: dict[str, float],
        side: str,
        joint_names: tuple[str, ...],
    ) -> list[float] | None:
        if not self.config.use_arm_velocity_action:
            return None

        prefix = f"{side}_arm"
        values: list[float] = []
        for joint in joint_names:
            key = f"{prefix}.{joint}.vel"
            if key not in action:
                return None
            values.append(float(action[key]))
        return values

    def _should_publish_arm_movej(self, side: str, positions: list[float]) -> bool:
        now = now_monotonic()
        last_positions = self._last_arm_movej_positions.get(side)
        last_time = self._last_arm_movej_time.get(side)

        if last_positions is None or last_time is None:
            self._last_arm_movej_positions[side] = list(positions)
            self._last_arm_movej_time[side] = now
            return True

        min_delta = max(0.0, float(self.config.arm_movej_min_delta_rad))
        max_delta = max(
            abs(float(new) - float(old))
            for new, old in zip(positions, last_positions, strict=True)
        )
        if max_delta < min_delta:
            return False

        publish_hz = float(self.config.arm_movej_publish_hz)
        if publish_hz > 0.0 and now - last_time < 1.0 / publish_hz:
            return False

        self._last_arm_movej_positions[side] = list(positions)
        self._last_arm_movej_time[side] = now
        return True

    def _estimated_arm_velocities(self, side: str, positions: list[float]) -> list[float]:
        now = now_monotonic()
        last_positions = self._last_record_data_positions.get(side)
        last_time = self._last_record_data_time.get(side)
        last_velocities = self._last_record_data_velocities.get(side)

        self._last_record_data_positions[side] = list(positions)
        self._last_record_data_time[side] = now

        if last_positions is None or last_time is None or now - last_time > self.config.stale_observation_s:
            velocities = [0.0] * len(positions)
            self._last_record_data_velocities[side] = velocities
            return velocities

        dt = max(now - last_time, 1e-3)
        max_vel = max(0.0, float(self.config.record_data_max_velocity_radps))
        velocities = [
            (float(new) - float(old)) / dt
            for new, old in zip(positions, last_positions, strict=True)
        ]
        if max_vel > 0.0:
            velocities = [min(max(v, -max_vel), max_vel) for v in velocities]

        alpha = min(max(float(self.config.record_data_velocity_alpha), 0.0), 1.0)
        if last_velocities is not None and len(last_velocities) == len(velocities):
            velocities = [
                alpha * float(new) + (1.0 - alpha) * float(old)
                for new, old in zip(velocities, last_velocities, strict=True)
            ]

        self._last_record_data_velocities[side] = velocities
        return velocities

    def _send_arm_action(
        self,
        client: H1RosClient,
        left_positions: list[float] | None,
        right_positions: list[float] | None,
        left_velocities: list[float] | None = None,
        right_velocities: list[float] | None = None,
    ) -> None:
        arm_command_mode = self.config.arm_command_mode.lower()
        if arm_command_mode == "record_data":
            if left_positions is None or right_positions is None:
                return
            left_velocities = left_velocities or self._estimated_arm_velocities("left", left_positions)
            right_velocities = right_velocities or self._estimated_arm_velocities("right", right_positions)
            max_vel = max(0.0, float(self.config.record_data_max_velocity_radps))
            if max_vel > 0.0:
                left_velocities = [min(max(float(v), -max_vel), max_vel) for v in left_velocities]
                right_velocities = [min(max(float(v), -max_vel), max_vel) for v in right_velocities]
            if self.config.record_data_use_fixed_joint7_velocity:
                if len(left_velocities) >= 7:
                    left_velocities[6] = float(self.config.record_data_left_joint7_velocity)
                if len(right_velocities) >= 7:
                    right_velocities[6] = float(self.config.record_data_right_joint7_velocity)
            client.publish_record_data(
                left_positions,
                right_positions,
                left_velocities,
                right_velocities,
            )
            return

        if arm_command_mode != "movej":
            raise ValueError(f"Unsupported arm_command_mode: {self.config.arm_command_mode}")

        if left_positions is not None and self._should_publish_arm_movej("left", left_positions):
            client.publish_arm_movej("left", left_positions)
        if right_positions is not None and self._should_publish_arm_movej("right", right_positions):
            client.publish_arm_movej("right", right_positions)

    def send_action(self, action: RobotAction) -> RobotAction:
        client = self._require_connected()
        normalized = normalize_action_dict(dict(action), self.action_feature_names)
        # Teleop may attach frame-to-frame ``.diff`` metrics; they are not commands.
        normalized = {key: value for key, value in normalized.items() if not key.endswith(".diff")}
        normalized = policy_action_to_hardware(normalized, self._policy_feature_map)
        self._action_filter.validate(normalized)
        snap = client.snapshot(include_images=False)
        self._validate_snapshot(snap)
        observation = self._scalar_observation_from_snapshot(snap)

        if self.config.send_action:
            normalized = self._action_filter.apply(normalized, observation)

        arm_command_mode = self.config.arm_command_mode.lower()
        if arm_command_mode == "record_data" and not self.config.record_data_apply_delta_limit:
            arm_action = {
                key: value
                for key, value in normalized.items()
                if key.startswith("left_arm.") or key.startswith("right_arm.")
            }
            other_action = {key: value for key, value in normalized.items() if key not in arm_action}
            clipped = {}
            if arm_action:
                clipped.update(self._limiter.clip_action(arm_action, observation, apply_delta=False))
            if other_action:
                clipped.update(self._limiter.clip_action(other_action, observation, apply_delta=True))
        else:
            clipped = self._limiter.clip_action(normalized, observation)

        if not self.config.send_action:
            return export_policy_features(clipped, self._policy_feature_map)

        self._action_filter.accept_limited(clipped)

        left_positions: list[float] | None = None
        left_velocities: list[float] | None = None
        if self.config.use_left_arm:
            left_positions = self._arm_positions_from_action(
                clipped, observation, "left", self.config.left_arm_joint_names
            )
            left_velocities = self._arm_velocities_from_action(
                clipped, "left", self.config.left_arm_joint_names
            )

        right_positions: list[float] | None = None
        right_velocities: list[float] | None = None
        if self.config.use_right_arm:
            right_positions = self._arm_positions_from_action(
                clipped, observation, "right", self.config.right_arm_joint_names
            )
            right_velocities = self._arm_velocities_from_action(
                clipped, "right", self.config.right_arm_joint_names
            )

        if self.config.use_left_arm or self.config.use_right_arm:
            self._send_arm_action(client, left_positions, right_positions, left_velocities, right_velocities)

        if self.config.use_gripper and self.config.send_gripper_action:
            client.publish_gripper(
                clipped.get("left_gripper.pos", 0.0),
                clipped.get("right_gripper.pos", 0.0),
            )

        # Active homogeneous teleop: publish the latest lift/base/reset code
        # received from the remapped leader stream, keeping one command path.
        client.publish_pending_joystick_codes()

        if self.config.use_lift and "lift.pos" in clipped:
            client.publish_lift(clipped["lift.pos"])

        if self.config.use_head:
            pitch = clipped.get("head.pitch.pos")
            yaw = clipped.get("head.yaw.pos")
            if pitch is not None or yaw is not None:
                client.publish_head(pitch=pitch, yaw=yaw)

        if self.config.use_base_velocity_action:
            client.publish_base_velocity(
                clipped.get("base.vx", 0.0),
                clipped.get("base.vy", 0.0),
                clipped.get("base.wz", 0.0),
            )

        return export_policy_features(clipped, self._policy_feature_map)

    def enter_teleop_mode(self) -> None:
        """Put both arms into teleop state and wait for them to settle.

        The ``20`` handshake is published to ``/joystick_info`` (follower) and,
        in active leader mode, to the remapped ``/leader/joystick_info``
        (leader). A short delay then gives the arms time to enter teleop mode
        before the control loop starts, matching LeRobot's non-interactive
        startup.
        """
        if self._teleop_mode_active:
            return
        client = self._require_connected()
        self._teleop_mode_active = True
        launcher = self._arm_node_launcher
        leader_started = launcher is not None and launcher.started
        log_offset = launcher.log_offset() if leader_started else 0
        try:
            client.publish_teleop_mode(
                self.config.teleop_mode_enter_value,
                wait_s=10.0,
                # One handshake only: repeating it makes the leader arm
                # re-run the enter action and visibly shake.
                repeats=1,
            )
            if (
                leader_started
                and launcher.log_available
                and not launcher.wait_for_log_markers(("joystick_info:20 ",), log_offset, 2.0)
            ):
                _logger.warning("主臂未确认收到遥操指令 20，重试一次")
                client.publish_teleop_mode(
                    self.config.teleop_mode_enter_value,
                    wait_s=2.0,
                    repeats=1,
                )
        except BaseException:
            self.exit_teleop_mode()
            raise

        ready_delay = max(self.config.teleop_ready_delay_s, 0.0)
        if ready_delay > 0:
            _logger.info("已发送遥操指令 20，等待 %.1f 秒后开始控制", ready_delay)
            time.sleep(ready_delay)

    def exit_teleop_mode(self) -> None:
        """Leave teleop mode without moving the arms.

        No ``21`` handshake is sent: the leader/follower stay where they are,
        so a workspace over a table is never swept by a "back" motion. The
        next ``20`` re-enters teleop from the same pose.
        """
        if not self._teleop_mode_active:
            return
        self._teleop_mode_active = False
        _logger.info("退出遥操：保持当前位置，不发送 21、不回位")

    def disconnect(self) -> None:
        try:
            self.exit_teleop_mode()
        finally:
            if self.client is not None:
                self.client.disconnect()
            self.client = None
            if self._arm_node_launcher is not None:
                self._arm_node_launcher.stop()
                self._arm_node_launcher = None
            self._limiter.reset()
            self._action_filter.reset()
