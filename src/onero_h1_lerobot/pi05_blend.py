"""Optional time-aligned crossfade for native LeRobot 0.6.1 background inference."""

import logging
from dataclasses import dataclass, field

import torch
from lerobot.policies.rtc.action_queue import ActionQueue
from lerobot.policies.rtc.configuration_rtc import RTCConfig
from lerobot.rollout import RolloutConfig
from lerobot.rollout.inference import InferenceEngineConfig, RTCInferenceConfig
from lerobot.rollout.inference.rtc import RTCInferenceEngine


@dataclass
class PI05RolloutConfig(RolloutConfig):
    inference: InferenceEngineConfig = field(
        default_factory=lambda: RTCInferenceConfig(
            rtc=RTCConfig(enabled=False),
            queue_threshold=25,
        )
    )
    linear_blend_steps: int = 0
    temporal_smoothing: bool = True
    min_smooth_steps: int = 8


def validate_blend_config(cfg: PI05RolloutConfig) -> None:
    if (
        cfg.strategy.type != "base"
        or cfg.inference.type != "rtc"
        or cfg.inference.rtc.enabled
        or cfg.use_torch_compile
    ):
        raise ValueError(
            "Chunk blending requires base strategy, async inference, RTC guidance off "
            "and torch.compile off"
        )
    threshold = cfg.inference.queue_threshold
    if getattr(cfg, "temporal_smoothing", False):
        if cfg.linear_blend_steps:
            raise ValueError("Choose temporal_smoothing or linear_blend_steps, not both")
        if not 1 <= threshold < cfg.policy.chunk_size or cfg.min_smooth_steps < 1:
            raise ValueError(
                "Require positive min_smooth_steps and 0 < queue_threshold < chunk_size"
            )
        return
    if not 1 <= cfg.linear_blend_steps < threshold or 2 * threshold >= cfg.policy.chunk_size:
        raise ValueError("Require 1 <= linear_blend_steps < queue_threshold < chunk_size / 2")


class _H1ChunkQueue(ActionQueue):
    """Crossfade absolute H1 joint targets in physical units before robot safety limits."""

    def __init__(self, cfg, steps: int):
        if cfg.enabled or steps < 1:
            raise ValueError("Chunk blending requires RTC off and a positive blend length")
        super().__init__(cfg)
        self.steps = steps

    def merge(
        self, original_actions, processed_actions, real_delay, action_index_before_inference=None
    ):
        # One producer. The consumer may advance throughout prediction and postprocessing.
        if (
            processed_actions.ndim != 2
            or processed_actions.shape[1] != 16
            or len(processed_actions) == 0
            or original_actions.shape != processed_actions.shape
            or not processed_actions.is_floating_point()
            or not torch.isfinite(processed_actions).all()
        ):
            raise ValueError("Expected a finite H1 action chunk of shape (T, 16)")
        with self.lock:
            if self.queue is None:
                self._append_actions_queue(original_actions, processed_actions)
                return

            # Align the predictions by actual policy ticks, not rounded wall time.
            if action_index_before_inference is None:
                raise ValueError("Missing action index at the start of prediction")
            consumed = self.last_index - action_index_before_inference
            if consumed < 0:
                raise ValueError("Invalid or stale prediction index")
            if consumed >= len(processed_actions):
                return
            tail = self.queue[self.last_index :]
            new = processed_actions[consumed:].clone()
            self._blend(tail, new)
            # LinearBlendQueue preserves scheduled old-tail grippers up to its short
            # crossfade; TemporalSmoothingQueue uses time-aligned fresh chunk grippers
            # without interpolation so frequent prefetching never delays grasp timing.
            if not isinstance(self, TemporalSmoothingQueue):
                overlap = min(len(tail), len(new))
                new[:overlap, 7::8] = tail[:overlap, 7::8]
            if not torch.isfinite(new).all():
                raise ValueError("Non-finite blended action")
            self.original_queue = original_actions[consumed:].clone()
            self.queue = new
            self.last_index = 0

    def _blend(self, tail: torch.Tensor, new: torch.Tensor) -> None:
        raise NotImplementedError


class LinearBlendQueue(_H1ChunkQueue):
    """Fixed-width fade at the end of the overlap."""

    def _blend(self, tail: torch.Tensor, new: torch.Tensor) -> None:
        start = max(0, len(tail) - self.steps)
        end = start + self.steps
        if end > len(new):
            raise ValueError("Insufficient future actions for crossfade")
        old = self.queue[-1:].expand(self.steps, -1).clone()
        old[: len(tail) - start] = tail[start:]
        new[:start] = tail[:start]
        weights = torch.arange(1, self.steps + 1, device=new.device, dtype=new.dtype)
        weights = weights[:, None] / (self.steps + 1)
        for arm in (slice(0, 7), slice(8, 15)):
            new[start:end, arm] = torch.lerp(old[:, arm], new[start:end, arm], weights)


class TemporalSmoothingQueue(_H1ChunkQueue):
    """Full-overlap linear transition schedule adapted for H1 circular joints."""

    def _blend(self, tail: torch.Tensor, new: torch.Tensor) -> None:
        if not len(tail):
            return
        width = min(max(len(tail), self.steps), len(new))
        indices = torch.arange(width, device=new.device)
        old = tail[indices.clamp_max(len(tail) - 1)]
        weights = (indices.to(new.dtype) / max(width - 1, 1))[:, None]
        # Map to the nearest equivalent angle before mixing either joint 1.
        # Keep endpoints exact, including the single-step (all old) case.
        for offset in (0, 8):
            arm = slice(offset, offset + 7)
            target = new[:width, arm]
            blended = torch.lerp(old[:, arm], target, weights)
            delta = target[:, 0] - old[:, offset]
            wrap = delta.abs() > torch.pi
            short = (delta + torch.pi) % (2 * torch.pi) - torch.pi
            angle = old[:, offset] + weights[:, 0] * short
            blended[wrap, 0] = (angle[wrap] + torch.pi) % (2 * torch.pi) - torch.pi
            blended[0] = old[0, arm]
            if width > 1:
                blended[-1] = target[-1]
            target.copy_(blended)


def install_blend_queue(engine: RTCInferenceEngine, steps: int, *, temporal: bool = False) -> None:
    # In 0.6.1 start() creates the queue. BaseStrategy.run() resumes the producer
    # only after setup(), so the empty queue can be exchanged here without races.
    if (
        not isinstance(engine, RTCInferenceEngine)
        or engine._policy_active.is_set()
        or engine.action_queue is None
        or not engine.action_queue.empty()
    ):
        raise RuntimeError("Expected a newly started, paused LeRobot background engine")
    queue_type = TemporalSmoothingQueue if temporal else LinearBlendQueue
    engine._action_queue = queue_type(engine.action_queue.cfg, steps)
    logging.info(
        "PI05 async %s enabled, steps=%d, RTC guidance disabled", queue_type.__name__, steps
    )
