"""Run native LeRobot PI05 with pre-action contract and loaded-weight guards."""

import json
import logging
import sys
from collections.abc import Sequence
from importlib.metadata import version
from pathlib import Path


def _find_cli_arg(args: Sequence[str], name: str) -> tuple[bool, str | None]:
    option = f"--{name}"
    found = False
    value: str | None = None
    index = 0
    while index < len(args):
        arg = args[index]
        if arg.startswith(f"{option}="):
            found = True
            value = arg.split("=", 1)[1]
        elif arg == option:
            found = True
            if index + 1 < len(args) and not args[index + 1].startswith("--"):
                value = args[index + 1]
                index += 1
            else:
                value = None
        index += 1
    return found, value


def _load_config_file(path_str: str | None) -> dict:
    if not path_str:
        return {}
    path = Path(path_str)
    if not path.is_file():
        return {}
    suffix = path.suffix.lower()
    try:
        if suffix in (".yaml", ".yml"):
            import yaml

            data = yaml.safe_load(path.read_text(encoding="utf-8"))
        elif suffix == ".json":
            data = json.loads(path.read_text(encoding="utf-8"))
        else:
            return {}
    except Exception:
        return {}
    return data if isinstance(data, dict) else {}


def _resolve_setting(args: Sequence[str], file_cfg: dict, dotted_key: str) -> tuple[bool, object]:
    found, value = _find_cli_arg(args, dotted_key)
    if found:
        return True, value
    current: object = file_cfg
    for part in dotted_key.split("."):
        if not isinstance(current, dict) or part not in current:
            return False, None
        current = current[part]
    return True, current


def _as_bool(value: object, *, default: bool = False) -> bool:
    if isinstance(value, bool):
        return value
    if value is None:
        return default
    text = str(value).strip().lower()
    if text in ("1", "true", "yes"):
        return True
    if text in ("0", "false", "no"):
        return False
    return default


def _as_int(value: object, *, default: int = 0) -> int:
    try:
        return int(value)  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return default


def apply_pi05_cli_defaults(cli_args: Sequence[str]) -> list[str]:
    """Default ``onero-h1-pi05-rollout`` to 25-step async temporal smoothing + arm Kalman."""
    resolved = list(cli_args)
    _, config_path = _find_cli_arg(resolved, "config_path")
    file_cfg = _load_config_file(config_path)

    has_inference_file = _find_cli_arg(resolved, "inference")[0] or isinstance(
        file_cfg.get("inference"), str
    )
    has_inf_type, inf_type_raw = _resolve_setting(resolved, file_cfg, "inference.type")
    inf_type = str(inf_type_raw) if has_inf_type and inf_type_raw is not None else "rtc"

    rtc_enabled = False
    if not has_inference_file:
        if not has_inf_type:
            resolved.append("--inference.type=rtc")
        if inf_type == "rtc":
            has_rtc_enabled, rtc_enabled_raw = _resolve_setting(
                resolved, file_cfg, "inference.rtc.enabled"
            )
            if has_rtc_enabled:
                rtc_enabled = _as_bool(rtc_enabled_raw, default=True)
            else:
                resolved.append("--inference.rtc.enabled=false")
            has_threshold, _ = _resolve_setting(
                resolved, file_cfg, "inference.queue_threshold"
            )
            if not has_threshold and not rtc_enabled:
                resolved.append("--inference.queue_threshold=25")

    has_temporal, _ = _resolve_setting(resolved, file_cfg, "temporal_smoothing")
    if not has_temporal:
        has_strategy_file = _find_cli_arg(resolved, "strategy")[0] or isinstance(
            file_cfg.get("strategy"), str
        )
        has_strategy_type, strategy_raw = _resolve_setting(resolved, file_cfg, "strategy.type")
        strategy_type = (
            str(strategy_raw) if has_strategy_type and strategy_raw is not None else "base"
        )
        _, blend_raw = _resolve_setting(resolved, file_cfg, "linear_blend_steps")
        _, compile_raw = _resolve_setting(resolved, file_cfg, "use_torch_compile")
        incompatible = (
            has_inference_file
            or has_strategy_file
            or inf_type != "rtc"
            or rtc_enabled
            or strategy_type != "base"
            or _as_int(blend_raw, default=0) != 0
            or _as_bool(compile_raw, default=False)
        )
        if incompatible:
            resolved.append("--temporal_smoothing=false")

    has_robot_file = _find_cli_arg(resolved, "robot")[0] or isinstance(
        file_cfg.get("robot"), str
    )
    has_robot_type, robot_type_raw = _resolve_setting(resolved, file_cfg, "robot.type")
    if (
        not has_robot_file
        and has_robot_type
        and str(robot_type_raw) == "onero_h1"
        and not _resolve_setting(resolved, file_cfg, "robot.action_filter")[0]
    ):
        resolved.append("--robot.action_filter=kalman")

    return resolved


def run_verified_rollout(cfg):
    from lerobot.rollout import build_rollout_context, create_strategy
    from lerobot.utils.process import ProcessSignalHandler
    from lerobot.utils.utils import init_logging
    from lerobot.utils.visualization_utils import init_visualization, shutdown_visualization

    from onero_h1_lerobot.pi05_inference import prepare_pi05_rollout, verify_loaded_pi05_weights

    if version("lerobot") != "0.6.1":
        raise RuntimeError("Guarded native PI05 rollout is qualified for LeRobot 0.6.1")
    checkpoint = prepare_pi05_rollout(cfg)
    temporal = getattr(cfg, "temporal_smoothing", False)
    blend_steps = getattr(cfg, "linear_blend_steps", 0)
    if temporal or blend_steps:
        from onero_h1_lerobot.pi05_blend import validate_blend_config

        validate_blend_config(cfg)
        if temporal:
            blend_steps = cfg.min_smooth_steps
    init_logging()
    handler = ProcessSignalHandler(use_threads=True, display_pid=False)
    context = None
    strategy = None
    verified = False
    try:
        if cfg.display_data:
            init_visualization(
                cfg.display_mode,
                session_name="rollout",
                ip=cfg.display_ip,
                port=cfg.display_port,
            )
        context = build_rollout_context(cfg, handler.shutdown_event)
        summary = verify_loaded_pi05_weights(context.policy.policy, checkpoint)
        logging.info("PI05 loaded-weight verification passed: %s", summary)
        verified = True
        strategy = create_strategy(cfg.strategy)
        strategy.setup(context)
        if blend_steps:
            from onero_h1_lerobot.pi05_blend import install_blend_queue

            install_blend_queue(context.policy.inference, blend_steps, temporal=temporal)
        strategy.run(context)
    except KeyboardInterrupt:
        logging.info("Interrupted by user")
    finally:
        if context is not None:
            if verified and strategy is not None:
                strategy.teardown(context)
            else:
                # A failed weight guard must never trigger native return-to-pose.
                try:
                    context.policy.inference.stop()
                finally:
                    try:
                        if context.hardware.teleop is not None:
                            context.hardware.teleop.disconnect()
                    finally:
                        context.hardware.robot_wrapper.inner.disconnect()
        if cfg.display_data:
            shutdown_visualization(cfg.display_mode)
    logging.info("Rollout finished")


def main(argv: Sequence[str] | None = None):
    from lerobot.configs import parser
    from lerobot.utils.import_utils import register_third_party_plugins

    import onero_h1_lerobot  # noqa: F401
    from onero_h1_lerobot.pi05_blend import PI05RolloutConfig

    register_third_party_plugins()

    # No future annotations: the parser must receive the actual config class.
    @parser.wrap()
    def run(cfg: PI05RolloutConfig):
        run_verified_rollout(cfg)

    cli_args = apply_pi05_cli_defaults(sys.argv[1:] if argv is None else argv)
    previous_argv = sys.argv
    sys.argv = [previous_argv[0] if previous_argv else "onero-h1-pi05-rollout", *cli_args]
    try:
        run()
    finally:
        sys.argv = previous_argv


if __name__ == "__main__":
    main()
