"""Recording settings of the runner's policy session (no LeRobot needed)."""
from types import SimpleNamespace

from xlerobot_policy import session, skill_runner


def test_encode_after_runs_turns_streaming_off() -> None:
    cfg = SimpleNamespace(dataset=SimpleNamespace(streaming_encoding=True))     # as sentry's validation leaves it
    assert session.encode_after_runs(cfg) and cfg.dataset.streaming_encoding is False
    assert not session.encode_after_runs(cfg)                                   # already off: unchanged
    assert not session.encode_after_runs(SimpleNamespace(dataset=None))         # base strategy: no recording


def test_runner_passes_session_option(monkeypatch) -> None:
    made = []

    class FakeLeRobotSession:
        def __init__(self, args, on_event, encode_after_run=True, engine_log=""):
            made.append((args, encode_after_run, engine_log))

    monkeypatch.setattr(session, "LeRobotSession", FakeLeRobotSession)
    skill_runner._lerobot_session({"args": ["--a"]}, None)
    skill_runner._lerobot_session({"args": ["--b"], "encode_after_run": False}, None, "/tmp/engine.log")
    assert made == [(["--a"], True, ""), (["--b"], False, "/tmp/engine.log")]
