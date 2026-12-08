"""进入 LeRobot reset 阶段时发送一次遥操握手。

LeRobot 的 reset 阶段就是一次 ``dataset=None`` 的 ``record_loop`` 调用。
本模块把 ``record_loop`` 包一层：进入 reset 先向两个 joystick 话题各发一次
``20``（回到起始姿态），然后按用户设置的 ``reset_time_s`` 正常执行。

只有显式设置了 ``--dataset.reset_time_s``（且大于 0）才发送握手；未设置时保持
LeRobot 原行为，不发送握手（LeRobot 默认值是 60，不能只看传进来的值）。
"""

from __future__ import annotations

import logging
import sys

_logger = logging.getLogger("onero_h1.reset_handshake")

_TOPICS = ("/joystick_info", "/leader/joystick_info")
# 用户可能在命令行显式指定 reset 时长（dracus 两种写法都支持）。
_RESET_TIME_FLAGS = ("--dataset.reset_time_s", "--reset_time_s")

# ``record_loop`` 被 ``@safe_stop_image_writer`` 装饰成 ``(*args, **kwargs)``，
# inspect.signature 拿不到真实参数名，只能按原始定义的位置解析。
_ARG_INDEX = {
    "robot": 0,
    "events": 1,
    "fps": 2,
    "dataset": 6,
    "control_time_s": 8,
}

_pub_node = None
_pubs = None


def _publish_handshake() -> None:
    """向两个 joystick 话题各发一次 ``20``，每个话题只发一条。"""
    global _pub_node, _pubs
    try:
        import rclpy
        from std_msgs.msg import Int32
    except Exception:
        return
    if not rclpy.ok():
        return

    if _pub_node is None:
        _pub_node = rclpy.create_node("onero_reset_handshake")
        _pubs = [_pub_node.create_publisher(Int32, topic, 10) for topic in _TOPICS]

    msg = Int32()
    msg.data = 20
    for pub in _pubs:
        pub.publish(msg)

    counts = [pub.get_subscription_count() for pub in _pubs]
    if any(count == 0 for count in counts):
        _logger.warning(
            "reset 阶段：握手 20 已发送，但订阅者为 0（/joystick_info=%d, "
            "/leader/joystick_info=%d），主臂可能未启动",
            counts[0],
            counts[1],
        )
    else:
        _logger.info(
            "reset 阶段：已发送握手 20（订阅者 /joystick_info=%d, /leader/joystick_info=%d）",
            counts[0],
            counts[1],
        )


def _reset_time_explicitly_set() -> bool:
    """命令行是否显式指定了 reset 时长。"""
    for arg in sys.argv[1:]:
        for flag in _RESET_TIME_FLAGS:
            if arg == flag or arg.startswith(flag + "="):
                return True
    return False


def _make_wrapper(original):
    def record_loop_with_reset(*args, **kwargs):
        def get(name):
            if name in kwargs:
                return kwargs[name]
            index = _ARG_INDEX[name]
            return args[index] if index < len(args) else None

        # 只有 reset 调用不带 dataset；录制调用原样透传。
        if get("dataset") is not None:
            return original(*args, **kwargs)

        reset_time_s = float(get("control_time_s") or 0.0)
        # 未显式设置 reset 时长，或设置为 0：不发送握手，保持 LeRobot 原行为。
        if reset_time_s <= 0 or not _reset_time_explicitly_set():
            return original(*args, **kwargs)

        _publish_handshake()
        return original(*args, **kwargs)

    record_loop_with_reset._onero_reset_handshake = True
    return record_loop_with_reset


def install_native_reset_handshake() -> None:
    """包装 ``lerobot_record.record_loop``；重复调用不会重复包装。"""
    try:
        import lerobot.scripts.lerobot_record as record_mod
    except Exception:
        return

    original = getattr(record_mod, "record_loop", None)
    if original is None or getattr(original, "_onero_reset_handshake", False):
        return

    record_mod.record_loop = _make_wrapper(original)
    _logger.info("已安装 reset 阶段握手补丁：进入 reset 发送一次握手 20")
