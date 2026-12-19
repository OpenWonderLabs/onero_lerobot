from types import SimpleNamespace

import pytest
import torch
from lerobot.policies.rtc.configuration_rtc import RTCConfig
from lerobot.rollout.inference.rtc import RTCInferenceEngine

from onero_h1_lerobot.pi05_blend import (
    LinearBlendQueue,
    TemporalSmoothingQueue,
    install_blend_queue,
    validate_blend_config,
)


def ramp(offset=0):
    return torch.arange(50, dtype=torch.float32)[:, None].repeat(1, 16) + offset


def test_crossfade_uses_consumed_ticks_and_preserves_gripper_schedule():
    q = LinearBlendQueue(RTCConfig(enabled=False), steps=6)
    old = ramp()
    q.merge(old, old, real_delay=19, action_index_before_inference=0)
    # The observation was sampled at t=34. Seven more actions are consumed
    # during prediction, although the wall clock rounds the latency up to eight.
    assert torch.equal(torch.stack([q.get() for _ in range(41)]), old[:41])
    new = ramp(34 + 7)
    q.merge(new, new, real_delay=8, action_index_before_inference=34)
    assert q.qsize() == 43
    actions = torch.stack([q.get() for _ in range(43)])
    assert torch.equal(actions[:3], old[41:44])
    assert torch.equal(actions[:9, 7::8], old[41:, 7::8])
    for arm in (slice(0, 7), slice(8, 15)):
        torch.testing.assert_close(actions[3:9, arm], old[44:, arm] + torch.arange(1, 7)[:, None])
    assert torch.equal(actions[9:], new[16:])
    assert torch.equal(old, ramp()) and torch.equal(new, ramp(41))
    assert q.get() is None


@pytest.mark.parametrize("remaining", [0, 2, 6, 9])
def test_late_prediction_holds_last_arm_target_and_clear_discards_history(remaining):
    q = LinearBlendQueue(RTCConfig(enabled=False), steps=6)
    old, new = ramp() * 0, ramp() * 0 + 7
    q.merge(old, old, 0)
    for _ in range(50 - remaining):
        q.get()
    q.merge(new, new, 15, 34)
    skip = max(0, remaining - 6)
    head = torch.stack([q.get() for _ in range(skip + 7)])
    torch.testing.assert_close(head[skip:, 0], torch.arange(1, 8, dtype=head.dtype))
    assert (head[:remaining, 7::8] == 0).all()
    assert (head[remaining:, 7::8] == 7).all()
    q.clear()
    q.merge(new, new, 20)
    assert torch.equal(q.get(), new[0])


def test_bad_prediction_cannot_corrupt_queued_actions():
    cfg = RTCConfig(enabled=False)
    q = LinearBlendQueue(cfg, steps=6)
    old = ramp()
    q.merge(old, old, 0)
    bad = ramp()
    bad[0, 7] = torch.nan
    with pytest.raises(ValueError, match="finite"):
        q.merge(bad, bad, 0, 0)
    with pytest.raises(ValueError, match="index"):
        q.merge(old, old, 0, 1)
    assert torch.equal(q.get_processed_left_over(), old)
    with pytest.raises(ValueError, match="RTC off"):
        LinearBlendQueue(RTCConfig(enabled=True), 6)


def test_blending_requires_background_engine_without_guidance():
    cfg = SimpleNamespace(
        strategy=SimpleNamespace(type="base"),
        inference=SimpleNamespace(type="rtc", rtc=RTCConfig(enabled=False), queue_threshold=16),
        policy=SimpleNamespace(chunk_size=50),
        use_torch_compile=False,
        linear_blend_steps=6,
    )
    validate_blend_config(cfg)
    cfg.inference.rtc.enabled = True
    with pytest.raises(ValueError, match="guidance"):
        validate_blend_config(cfg)
    cfg.inference.type = "sync"
    with pytest.raises(ValueError, match="async"):
        validate_blend_config(cfg)
    cfg.inference.type = "rtc"
    cfg.inference.rtc.enabled = False
    for threshold in (6, 25):
        cfg.inference.queue_threshold = threshold
        with pytest.raises(ValueError, match="queue_threshold"):
            validate_blend_config(cfg)


def test_queue_is_installed_only_while_engine_is_paused():
    engine = RTCInferenceEngine(
        None,
        SimpleNamespace(steps=[]),
        None,
        SimpleNamespace(robot_type="onero_h1"),
        RTCConfig(enabled=False),
        {},
        "test",
        30,
        "cpu",
        rtc_queue_threshold=16,
    )
    with pytest.raises(RuntimeError):
        install_blend_queue(engine, 6)
    engine.start()
    try:
        install_blend_queue(engine, 6)
        assert isinstance(engine.action_queue, LinearBlendQueue)
        engine.resume()
        with pytest.raises(RuntimeError):
            install_blend_queue(engine, 6)
    finally:
        engine.stop()


@pytest.mark.parametrize(
    ("remaining", "minimum", "fresh"),
    [(33, 8, 43), (3, 8, 43), (4, 8, 6), (1, 1, 5), (0, 8, 12), (3, 8, 0)],
)
def test_temporal_full_overlap_schedule(remaining, minimum, fresh):
    q = TemporalSmoothingQueue(RTCConfig(enabled=False), minimum)
    old = ramp() / 100
    new = ramp(55)[: fresh + 7] / 100
    q.merge(old, old, 20, 0)
    for _ in range(50 - remaining):
        q.get()
    # Only seven actions were actually consumed, despite a reported eight.
    q.merge(new, new, 8, 50 - remaining - 7)
    tail = old[50 - remaining :]
    if not fresh:
        assert torch.equal(q.get_processed_left_over(), tail)
        return
    expected = new[7:].clone()
    if remaining:
        width = min(max(remaining, minimum), fresh)
        for i in range(width):
            old_weight = 1 - i / max(width - 1, 1)
            expected[i] = old_weight * tail[min(i, remaining - 1)] + (1 - old_weight) * new[7 + i]
        # Padding and blending apply only to arm targets; grippers follow the
        # time-aligned fresh chunk directly without interpolation or old-tail lag.
        expected[:, 7::8] = new[7:, 7::8]
    torch.testing.assert_close(q.get_processed_left_over(), expected)
    assert torch.equal(q.get_left_over(), new[7:])


def test_temporal_wraps_both_first_joints_and_adopts_fresh_grippers():
    q = TemporalSmoothingQueue(RTCConfig(enabled=False), 3)
    old = torch.zeros(3, 16)
    old[:, 0], old[:, 8] = 3.13, -3.13
    new = -old
    new[:, 7::8] = 1
    q.merge(old, old, 0)
    q.merge(new, new, 0, 0)
    result = q.get_processed_left_over()
    assert torch.equal(result[0, :7], old[0, :7])
    assert torch.equal(result[0, 8:15], old[0, 8:15])
    assert (result[1, 0::8].abs() > 3.13).all()
    assert torch.equal(result[-1, 0::8], new[-1, 0::8])
    assert (result[:, 7::8] == 1).all()


def test_temporal_frequent_prefetch_does_not_delay_gripper_opening():
    q = TemporalSmoothingQueue(RTCConfig(enabled=False), 8)
    closed = torch.zeros(50, 16)
    closed[:, 7::8] = 0.02
    q.merge(closed, closed, 0, action_index_before_inference=0)
    for _ in range(17):
        q.get()
    opened = torch.ones(50, 16) * 0.5
    opened[:, 7] = 0.55
    opened[:, 15] = 0.02
    q.merge(opened, opened, 7, action_index_before_inference=10)
    queued = q.get_processed_left_over()
    assert queued.shape == (43, 16)
    assert torch.all(queued[:, 7] == 0.55)
    assert torch.all(queued[:, 15] == 0.02)
    assert float(queued[0, 1]) == 0.0
    assert abs(float(queued[32, 1]) - 0.5) < 1e-6


@pytest.mark.parametrize("threshold", [25, 40])
def test_temporal_accepts_large_overlap_and_rejects_double_blending(threshold):
    cfg = SimpleNamespace(
        strategy=SimpleNamespace(type="base"),
        inference=SimpleNamespace(
            type="rtc", rtc=RTCConfig(enabled=False), queue_threshold=threshold
        ),
        policy=SimpleNamespace(chunk_size=50),
        use_torch_compile=False,
        temporal_smoothing=True,
        min_smooth_steps=8,
        linear_blend_steps=0,
    )
    validate_blend_config(cfg)
    cfg.linear_blend_steps = 6
    with pytest.raises(ValueError, match="not both"):
        validate_blend_config(cfg)
    cfg.linear_blend_steps = 0
    cfg.min_smooth_steps = 0
    with pytest.raises(ValueError, match="min_smooth_steps"):
        validate_blend_config(cfg)
