import json
from threading import Event
from types import SimpleNamespace

import pytest
import torch
from test_pi05_inference import make_config, saved_policy

from onero_h1_lerobot.cli.pi05_rollout import main, run_verified_rollout
from onero_h1_lerobot.pi05_blend import PI05RolloutConfig, validate_blend_config


def test_weight_guard_precedes_strategy_start_and_never_returns_pose_on_failure(
    tmp_path, monkeypatch
):
    cfg = make_config(tmp_path)
    cfg.display_data = False
    cfg.strategy = SimpleNamespace(type="base")
    cfg.return_to_initial_position = True
    policy, _ = saved_policy(tmp_path)
    with torch.no_grad():
        policy.model.weight.add_(1)
    events = []
    context = SimpleNamespace(
        policy=SimpleNamespace(
            policy=policy, inference=SimpleNamespace(stop=lambda: events.append("stop"))
        ),
        hardware=SimpleNamespace(
            teleop=None,
            robot_wrapper=SimpleNamespace(
                inner=SimpleNamespace(disconnect=lambda: events.append("disconnect")),
            ),
        ),
    )
    monkeypatch.setattr("lerobot.rollout.build_rollout_context", lambda *_args: context)
    monkeypatch.setattr(
        "lerobot.rollout.create_strategy", lambda *_args: pytest.fail("strategy started")
    )
    monkeypatch.setattr(
        "lerobot.utils.process.ProcessSignalHandler",
        lambda **_kwargs: SimpleNamespace(shutdown_event=Event()),
    )
    with pytest.raises(ValueError, match="does not match checkpoint"):
        run_verified_rollout(cfg)
    assert events == ["stop", "disconnect"]


def test_verified_policy_uses_the_native_strategy_lifecycle(tmp_path, monkeypatch):
    cfg = make_config(tmp_path)
    cfg.display_data = False
    cfg.strategy = SimpleNamespace(type="base")
    policy, _ = saved_policy(tmp_path)
    context = SimpleNamespace(policy=SimpleNamespace(policy=policy))
    events = []
    strategy = SimpleNamespace(
        **{
            key: (lambda _ctx, event=key: events.append(event))
            for key in ("setup", "run", "teardown")
        }
    )
    monkeypatch.setattr("lerobot.rollout.build_rollout_context", lambda *_args: context)
    monkeypatch.setattr("lerobot.rollout.create_strategy", lambda *_args: strategy)
    monkeypatch.setattr(
        "lerobot.utils.process.ProcessSignalHandler",
        lambda **_kwargs: SimpleNamespace(shutdown_event=Event()),
    )
    run_verified_rollout(cfg)
    assert events == ["setup", "run", "teardown"]


def test_guarded_context_never_starts_leader_or_sends_teleop_handshake(tmp_path, monkeypatch):
    cfg = make_config(tmp_path)
    cfg.display_data = False
    cfg.robot.auto_start_arm_node = True
    cfg.robot.auto_enter_teleop = True

    def build(config, _event):
        assert not config.robot.auto_start_arm_node
        assert not config.robot.auto_enter_teleop
        raise RuntimeError("stopped before robot connection")

    monkeypatch.setattr("lerobot.rollout.build_rollout_context", build)
    monkeypatch.setattr(
        "lerobot.utils.process.ProcessSignalHandler",
        lambda **_kwargs: SimpleNamespace(shutdown_event=Event()),
    )
    with pytest.raises(RuntimeError, match="before robot connection"):
        run_verified_rollout(cfg)


def _parse_cli_rollout(tmp_path, monkeypatch, extra_args=()):
    captured = {}
    monkeypatch.setattr(
        "lerobot.configs.PreTrainedConfig.from_pretrained",
        lambda *_args, **_kwargs: SimpleNamespace(
            type="pi05",
            device="cpu",
            chunk_size=50,
            pretrained_path=str(tmp_path),
        ),
    )
    monkeypatch.setattr(
        "onero_h1_lerobot.cli.pi05_rollout.run_verified_rollout",
        lambda cfg: captured.setdefault("cfg", cfg),
    )
    main(
        [
            f"--policy.path={tmp_path}",
            "--robot.type=onero_h1",
            "--robot.fill_missing_images=false",
            *extra_args,
        ]
    )
    return captured["cfg"]


def test_pi05_cli_defaults_to_25step_temporal_smoothing_and_arm_only_kalman(
    tmp_path, monkeypatch
):
    fields = PI05RolloutConfig.__dataclass_fields__
    default_inference = fields["inference"].default_factory()
    assert default_inference.type == "rtc"
    assert not default_inference.rtc.enabled
    assert default_inference.queue_threshold == 25
    assert fields["temporal_smoothing"].default is True
    assert fields["min_smooth_steps"].default == 8
    assert fields["linear_blend_steps"].default == 0

    cfg = _parse_cli_rollout(tmp_path, monkeypatch)
    validate_blend_config(cfg)
    assert cfg.inference.type == "rtc"
    assert not cfg.inference.rtc.enabled
    assert cfg.inference.queue_threshold == 25
    assert cfg.temporal_smoothing is True
    assert cfg.min_smooth_steps == 8
    assert cfg.linear_blend_steps == 0
    assert cfg.robot.action_filter == "kalman"
    assert cfg.robot.kalman_filter_grippers is False


def test_pi05_cli_respects_threshold_sync_linear_rtc_and_filter_overrides(
    tmp_path, monkeypatch
):
    cfg10 = _parse_cli_rollout(tmp_path, monkeypatch, ["--inference.queue_threshold=40"])
    validate_blend_config(cfg10)
    assert cfg10.inference.type == "rtc"
    assert not cfg10.inference.rtc.enabled
    assert cfg10.inference.queue_threshold == 40
    assert cfg10.temporal_smoothing is True
    assert cfg10.robot.action_filter == "kalman"
    assert cfg10.robot.kalman_filter_grippers is False

    cfg_sync = _parse_cli_rollout(
        tmp_path, monkeypatch, ["--inference.type=sync", "--robot.action_filter=none"]
    )
    assert cfg_sync.inference.type == "sync"
    assert cfg_sync.temporal_smoothing is False
    assert cfg_sync.robot.action_filter == "none"

    cfg_linear = _parse_cli_rollout(
        tmp_path,
        monkeypatch,
        [
            "--inference.queue_threshold=16",
            "--linear_blend_steps=6",
            "--robot.kalman_filter_grippers=true",
        ],
    )
    validate_blend_config(cfg_linear)
    assert cfg_linear.temporal_smoothing is False
    assert cfg_linear.linear_blend_steps == 6
    assert cfg_linear.robot.kalman_filter_grippers is True

    cfg_rtc = _parse_cli_rollout(
        tmp_path, monkeypatch, ["--inference.type=rtc", "--inference.rtc.enabled=true"]
    )
    assert cfg_rtc.inference.rtc.enabled is True
    assert cfg_rtc.temporal_smoothing is False

    cfg_conflict = _parse_cli_rollout(
        tmp_path, monkeypatch, ["--inference.type=sync", "--temporal_smoothing=true"]
    )
    with pytest.raises(ValueError, match="async"):
        validate_blend_config(cfg_conflict)


def test_pi05_cli_defaults_respect_yaml_config_path_overrides(tmp_path, monkeypatch):
    cfg_file = tmp_path / "rollout.json"
    cfg_file.write_text(
        json.dumps(
            {
                "policy": {"path": str(tmp_path)},
                "robot": {"type": "onero_h1", "fill_missing_images": False, "action_filter": "none"},
                "inference": {"type": "sync"},
            }
        ),
        encoding="utf-8",
    )
    captured = {}
    monkeypatch.setattr(
        "lerobot.configs.PreTrainedConfig.from_pretrained",
        lambda *_args, **_kwargs: SimpleNamespace(
            type="pi05",
            device="cpu",
            chunk_size=50,
            pretrained_path=str(tmp_path),
        ),
    )
    monkeypatch.setattr(
        "onero_h1_lerobot.cli.pi05_rollout.run_verified_rollout",
        lambda cfg: captured.setdefault("cfg", cfg),
    )
    main([f"--config_path={cfg_file}"])
    cfg = captured["cfg"]
    assert cfg.inference.type == "sync"
    assert cfg.temporal_smoothing is False
    assert cfg.robot.action_filter == "none"
