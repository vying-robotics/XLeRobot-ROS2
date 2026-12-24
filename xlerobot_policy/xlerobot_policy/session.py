"""Policy session for the skill runner: a LeRobot rollout kept warm, driven by LeRobot's RolloutController.

One session = one policy (local or served) on the xlerobot_ros robot; skills switch by task text (set_task).
Built from the same flags as lerobot-rollout (training/rollout_real.sh), e.g.
    --robot.type=xlerobot_ros --robot.cameras={...} --policy.path=... --inference.type=remote ...
    --strategy.type=sentry --dataset.repo_id=local/flywheel_... (records every run)
    or --strategy.type=base (no recording)
"""
from collections.abc import Callable
import logging
from pathlib import Path
import sys
import threading
import traceback
from typing import Protocol

EventCallback = Callable[[str, str | None], None]   # (event name, VLM answer or error)


class Session(Protocol):
    """What the skill runner needs from a policy session (LeRobotSession, or a fake in tests)."""

    def start(self, task: str) -> bool: ...
    def reset(self) -> bool: ...
    def end(self) -> bool: ...                    # stop where arms are (hold ending), no return move
    def ask(self, question: str) -> str: ...      # "queued" or a rejection reason, answer arrives as an event
    def episodes_recorded(self) -> int: ...       # -1 when not recording
    def requests(self) -> int: ...                # observations sent to policy server so far, -1: local policy
    def diagnose(self) -> str: ...                # remote engine state and where its worker waits, one line
    @property
    def failed(self) -> str | None: ...           # failure text once the session can't continue
    def close(self) -> None: ...


def parse_rollout_config(args: list[str]):
    """lerobot-rollout flags -> RolloutConfig through LeRobot's own parser (reads sys.argv, e.g. for --policy.path)."""
    # Registers camera type opencv (as lerobot-rollout)
    from lerobot.cameras.opencv import OpenCVCameraConfig  # noqa: F401
    from lerobot.configs import parser
    from lerobot.rollout.configs import RolloutConfig
    from lerobot.utils import register_third_party_plugins
    # Registers --robot.type=xlerobot_ros
    import xlerobot_policy.xlerobot_ros  # noqa: F401

    register_third_party_plugins()          # as lerobot-rollout: pip-installed robot / policy plugins

    @parser.wrap()
    def parse(cfg: RolloutConfig) -> RolloutConfig:
        return cfg

    saved = sys.argv
    sys.argv = ["skill_runner", *args]      # ROS node's own arguments come back afterwards
    try:
        return parse()
    finally:
        sys.argv = saved


def encode_after_runs(cfg) -> bool:
    """Record frames as images during a run and encode video when the run's episode is saved; True if changed.

    LeRobot's sentry strategy forces streaming encoding (video encoded inside control loop) so its saves stay
    near-instant. In the runner that cost the loop: ~19 Hz and down to 10 with 3 cameras on Orin, and local RTC
    starved. Without it, image-writer threads save frames as the run goes and video is encoded when
    sentry saves the run's episode: when the run ends (episodes rotate only after ~29 min of video), as
    rollout_real.sh records at 29 Hz.
    """
    dataset = getattr(cfg, "dataset", None)
    if dataset is None or not dataset.streaming_encoding:
        return False
    dataset.streaming_encoding = False
    return True


class LeRobotSession:
    """Builds the rollout context once (robot connected, policy loaded or server connected), then runs segments."""

    def __init__(self, args: list[str], on_event: EventCallback, encode_after_run: bool = True,
                 engine_log: str = ""):
        """engine_log: file for LeRobot's remote inference and transport events (DEBUG), "" for none."""
        if engine_log:
            log_engine(engine_log)
        from lerobot.rollout import (
            build_rollout_context,
            create_strategy,
            LinkedEvent,
            RolloutController,
        )

        self._on_event = on_event
        self.cfg = parse_rollout_config(args)
        if encode_after_run:
            encode_after_runs(self.cfg)
        self._parent = threading.Event()
        self.ctx = build_rollout_context(self.cfg, LinkedEvent(self._parent))
        self.strategy = create_strategy(self.cfg.strategy)
        self.strategy.setup(self.ctx)
        self.controller = RolloutController(self.strategy, self.ctx, on_event=self._event)
        self._serve = threading.Thread(target=self.controller.serve, name="rollout-serve", daemon=True)
        self._serve.start()

    def _event(self, event, payload) -> None:
        text = None
        if payload is not None:
            text = payload.answer if payload.answer is not None else f"error: {payload.error}"
        self._on_event(event.value, text)

    def start(self, task: str) -> bool:
        self.controller.set_task(task)   # True only when text changed, so check the result instead
        return self.controller.task == task and self.controller.start()

    def reset(self) -> bool:
        """Request return to rest. Completion arrives as reset_done event.

        RolloutController.reset() returns True only when it had to restore the launch task text,
            so its result is not an acceptance flag:
            a skill using launch task gets False although the reset runs.
        """
        self.controller.reset()
        return not (self.controller.stopped or self.controller.failed)

    def end(self) -> bool:
        """Stop run where the arms are (hold ending): no return move. Completion arrives as segment_ended event.

        RolloutController has no public call for this (its reset() always queues return move),
            so same steps as reset() minus return request and the task restore:
                policy paused, segment stopped.
            The recording strategy then saves episode, LeRobot applies its segment-end hold (driver keeps last targets)
            and emits segment_ended.

        False when no segment is running.
        """
        c = self.controller
        with c._control_lock:
            if c._stopped.is_set() or c._stop_requested.is_set() or not c._running.is_set():
                return False
            c._start_requested.clear()
            c._ctx.policy.inference.pause()
            c._segment_stop.set()
            c._wake.set()
        return True

    def ask(self, question: str) -> str:
        return self.controller.ask(question).value

    def episodes_recorded(self) -> int:
        dataset = self.ctx.data.dataset   # None with base strategy (no recording)
        return int(dataset.meta.total_episodes) if dataset is not None else -1

    def requests(self) -> int:
        """Observations sent to policy server since the session opened (-1: local policy, nothing to count).

        Runner's first-request check after a hold: tray lowers whose client never asked for actions.
        """
        client = getattr(self.ctx.policy.inference, "client", None)
        return int(getattr(client, "_request_sequence", -1)) if client is not None else -1

    def diagnose(self) -> str:
        """Remote engine state and where its worker thread waits, for runner log (tray lowering stall)."""
        engine = self.ctx.policy.inference
        client, runtime, hold = (getattr(engine, a, None) for a in ("client", "runtime", "_hold"))
        parts = [f"control={getattr(engine, '_control', '?')}",
                 f"acked_generation={getattr(client, 'generation', '?')}",
                 f"generation={getattr(runtime, 'generation', '?')}",
                 f"active={getattr(runtime, 'active', '?')}", f"held={getattr(runtime, 'held', '?')}",
                 f"pending={getattr(runtime, 'pending', '?') is not None}",
                 f"hold_requested={getattr(hold, 'requested', '?')}", f"hold_ready={getattr(hold, 'ready', '?')}",
                 f"present={getattr(client, 'present', '?')}", f"requests={self.requests()}"]
        thread = getattr(engine, "_thread", None)
        frame = sys._current_frames().get(thread.ident) if thread is not None and thread.ident else None
        if frame is not None:
            stack = reversed(traceback.extract_stack(frame)[-4:])
            parts.append("worker at " + " < ".join(f"{Path(f.filename).name}:{f.lineno} {f.name}" for f in stack))
        return ", ".join(parts)

    @property
    def failed(self) -> str | None:
        return self.controller.failure_traceback if self.controller.failed else None

    @property
    def runs_file(self) -> str:
        """runs.csv next to the recorded dataset (skill, outcome, episode per run), empty when not recording."""
        dataset = self.ctx.data.dataset
        return str(Path(dataset.root) / "runs.csv") if dataset is not None else ""

    def close(self) -> None:
        self.controller.stop()
        self._serve.join(timeout=30.0)
        self.strategy.teardown(self.ctx)   # finalizes a recorded dataset


def log_engine(path: str) -> None:
    """Write remote inference and transport events (DEBUG) to path; session.py never calls init_logging.

    Not propagated, so console keeps today's output; warnings and errors still reach stderr.
    """
    file = logging.FileHandler(Path(path).expanduser())
    file.setLevel(logging.DEBUG)
    file.setFormatter(logging.Formatter("%(asctime)s.%(msecs)03d %(threadName)s %(name)s %(levelname)s %(message)s",
                                        "%H:%M:%S"))
    console = logging.StreamHandler()
    console.setLevel(logging.WARNING)
    for name in ("lerobot.remote_inference", "lerobot.transport"):
        log = logging.getLogger(name)
        for old in [h for h in log.handlers if getattr(h, "engine_log", False)]:   # previous session's (a switch)
            log.removeHandler(old)
            old.close()
        log.setLevel(logging.DEBUG)
        log.propagate = False
        for handler in (file, console):
            handler.engine_log = True
            log.addHandler(handler)
