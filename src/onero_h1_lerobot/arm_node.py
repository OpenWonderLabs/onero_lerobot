from __future__ import annotations

import logging
import os
import shutil
import signal
import subprocess
import time
from pathlib import Path

_logger = logging.getLogger("onero_h1.arm_node")

# 主臂固定端口（由 robot_ws 的 udev 规则生成）
DEVICE_PATHS = ("/dev/ttyMasterCANL", "/dev/ttyMasterCANR")
# 用于识别已运行实例的进程特征（兼容本地 install/ 与 /opt/robot-h1 两种路径）
PROCESS_MARKER = "armcontrol/lib/armcontrol/arm_record_node"


# 主臂 remap 后的夹爪/遥操握手话题，避免与 LeRobot 发布的 /joystick_info 抢占。
LEADER_JOYSTICK_TOPIC = "/leader/joystick_info"


def resolve_remaps(mode: str) -> list[tuple[str, str]]:
    """Return ROS remaps for the homogeneous leader arm program.

    In ``teleop`` mode LeRobot owns the follower command path, so both the arm
    command and the gripper/handshake channel are redirected: the leader must
    not publish ``/record_data`` or ``/joystick_info`` while LeRobot's control
    loop publishes them. LeRobot subscribes to ``/leader/joystick_info``, records
    the gripper action, and forwards it on the standard ``/joystick_info`` topic.
    """
    if mode == "teleop":
        return [
            ("/record_data", "/leader/arm_data"),
            ("/joystick_info", LEADER_JOYSTICK_TOPIC),
        ]
    return []


class ArmNodeLauncher:
    """按需启动 H1 主臂桥接程序 ``arm_record_node``。

    LeRobot 连接机器人时自动调用；若程序未安装、设备不存在或已有实例在运行，
    则安静跳过，不影响其他流程。
    """

    def __init__(
        self,
        executable: str = "arm_record_node",
        remaps: list[tuple[str, str]] | None = None,
    ) -> None:
        self._executable = executable
        self._remaps = remaps or []
        self._process: subprocess.Popen | None = None
        self._started_by_us = False
        self._log_path: Path | None = None
        self._log_file = None

    def _close_log(self) -> None:
        if self._log_file is not None:
            try:
                self._log_file.close()
            except OSError:
                pass
            self._log_file = None

    @property
    def started(self) -> bool:
        return self._started_by_us

    @property
    def log_available(self) -> bool:
        return self._log_path is not None

    def log_offset(self) -> int:
        """Current size of the leader log, used as a scan start point."""
        if self._log_path is None:
            return 0
        try:
            return self._log_path.stat().st_size
        except OSError:
            return 0

    def wait_for_log_markers(
        self,
        markers: tuple[str, ...],
        start_offset: int,
        timeout_s: float,
    ) -> bool:
        """Wait for all ``markers`` to appear in the leader log.

        Used to confirm the ``20`` handshake (``joystick_info:20``) before the
        control loop starts.
        """
        if self._log_path is None:
            return False
        deadline = time.monotonic() + timeout_s
        found: set[str] = set()
        while True:
            try:
                with self._log_path.open("rb") as handle:
                    handle.seek(start_offset)
                    data = handle.read().decode("utf-8", "ignore")
            except OSError:
                data = ""
            for marker in markers:
                if marker in data:
                    found.add(marker)
            if len(found) == len(markers):
                return True
            if time.monotonic() >= deadline:
                return False
            if self._process is not None and self._process.poll() is not None:
                return False
            time.sleep(0.1)

    def _running_pids(self) -> list[int]:
        """Return PIDs of running leader arm programs (excluding this process)."""
        try:
            result = subprocess.run(
                ["pgrep", "-f", PROCESS_MARKER],
                capture_output=True,
                text=True,
                check=False,
            )
        except FileNotFoundError:
            return []
        pids: list[int] = []
        for token in result.stdout.split():
            try:
                pid = int(token)
            except ValueError:
                continue
            if pid != os.getpid():
                pids.append(pid)
        return pids

    def is_running(self) -> bool:
        return bool(self._running_pids())

    def _terminate_existing(self) -> bool:
        """Stop an already-running leader so it can restart with this remap set."""
        pids = self._running_pids()
        if not pids:
            return True
        _logger.warning(
            "检测到已在运行的主臂程序 (pid=%s)，先停止再按本次 remap 重新启动",
            ", ".join(str(pid) for pid in pids),
        )
        for pid in pids:
            try:
                os.kill(pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            except PermissionError:
                _logger.error("无权限停止主臂程序 pid=%d", pid)

        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            if not self._running_pids():
                _logger.info("已停止旧主臂程序，等待其释放设备后重新启动")
                return True
            time.sleep(0.1)

        for pid in self._running_pids():
            try:
                os.kill(pid, signal.SIGKILL)
            except (ProcessLookupError, PermissionError):
                pass
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            if not self._running_pids():
                return True
            time.sleep(0.1)

        _logger.error("无法停止已有主臂程序，跳过自动启动")
        return False

    def start(self) -> bool:
        if self.is_running():
            if not self._remaps:
                _logger.info("主臂程序已在运行，跳过自动启动")
                return False
            if not self._terminate_existing():
                return False
            # Give the old instance a moment to release ROS topics and serial devices.
            time.sleep(0.5)

        executable = shutil.which(self._executable)
        if executable is None:
            # 部署脚本把入口装在 ~/.local/bin。
            fallback = Path.home() / ".local" / "bin" / self._executable
            if fallback.is_file():
                executable = str(fallback)
            else:
                _logger.info("未找到 %s，跳过自动启动主臂", self._executable)
                return False

        missing = [path for path in DEVICE_PATHS if not Path(path).exists()]
        if missing:
            _logger.warning("未检测到主臂设备 %s，跳过自动启动", ", ".join(missing))
            return False

        command = [executable]
        if self._remaps:
            command.append("--ros-args")
            for source, target in self._remaps:
                command.extend(["-r", f"{source}:={target}"])

        _logger.info("自动启动主臂程序: %s", " ".join(command))

        # 主臂程序日志很多，默认写入文件，避免污染 LeRobot 终端输出。
        stdout = None
        stderr = None
        if os.environ.get("ONERO_H1_ARM_NODE_LOG", "").strip().lower() not in {
            "1",
            "true",
            "yes",
            "on",
        }:
            try:
                log_dir = Path.home() / ".cache" / "onero_h1"
                log_dir.mkdir(parents=True, exist_ok=True)
                self._log_path = log_dir / "arm_record_node.log"
                self._log_file = self._log_path.open("wb")
                stdout = self._log_file
                stderr = subprocess.STDOUT
                _logger.info(
                    "主臂输出已隐藏，日志写入 %s（ONERO_H1_ARM_NODE_LOG=1 可显示到终端）",
                    self._log_path,
                )
            except OSError as exc:
                _logger.warning("无法创建主臂日志文件，输出将被丢弃: %s", exc)
                stdout = subprocess.DEVNULL
                stderr = subprocess.DEVNULL

        try:
            # New session: terminal Ctrl+C only goes to the foreground process
            # group, so the leader arm keeps running while teleop/recording is
            # active. Its lifetime is managed by ``stop()``.
            self._process = subprocess.Popen(
                command,
                stdin=subprocess.DEVNULL,
                stdout=stdout,
                stderr=stderr,
                start_new_session=True,
            )
        except OSError as exc:
            _logger.warning("主臂程序启动失败: %s", exc)
            self._process = None
            self._close_log()
            return False

        # 快速确认进程没有立即退出
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            if self._process.poll() is not None:
                _logger.warning("主臂程序启动后立即退出 (code=%s)", self._process.returncode)
                self._process = None
                self._close_log()
                return False
            time.sleep(0.1)

        self._started_by_us = True
        return True

    def stop(self) -> None:
        if self._process is None or not self._started_by_us:
            return
        _logger.info("停止自动启动的主臂程序")
        self._process.terminate()
        try:
            self._process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self._process.kill()
            self._process.wait()
        self._process = None
        self._started_by_us = False
        self._close_log()
