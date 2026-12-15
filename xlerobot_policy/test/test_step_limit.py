"""step_limit.py without ROS: python3 -m pytest test/test_step_limit.py."""
import importlib.util
from pathlib import Path

import pytest

SPEC = importlib.util.spec_from_file_location(
    "step_limit", Path(__file__).parents[1] / "xlerobot_policy" / "step_limit.py")
sl = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(sl)


def test_seam_jump_becomes_a_ramp():
    ref = {"a.pos": 10.0}
    sent = []
    for _ in range(10):                                   # policy keeps asking for 72 deg (a 62 deg seam)
        ref = sl.limit_steps({"a.pos": 72.0}, ref, 8.0)
        sent.append(ref["a.pos"])
    assert sent[:8] == [18.0, 26.0, 34.0, 42.0, 50.0, 58.0, 66.0, 72.0]    # 8 deg a tick, then there
    assert sent[8:] == [72.0, 72.0]


def test_small_steps_and_both_directions():
    assert sl.limit_steps({"a.pos": 13.0}, {"a.pos": 10.0}, 8.0) == {"a.pos": 13.0}    # normal motion untouched
    assert sl.limit_steps({"a.pos": -50.0}, {"a.pos": 10.0}, 8.0) == {"a.pos": 2.0}
    assert sl.limit_steps({"a.pos": 18.0}, {"a.pos": 10.0}, 8.0) == {"a.pos": 18.0}    # exactly the cap


def test_grippers_exempt_and_missing_reference_passes():
    out = sl.limit_steps({"g.pos": 90.0, "a.pos": 40.0, "new.pos": 5.0}, {"g.pos": 0.0, "a.pos": 0.0}, 8.0,
                         exempt=frozenset({"g.pos"}))
    assert out == {"g.pos": 90.0, "a.pos": 8.0, "new.pos": 5.0}


def test_cap_must_be_positive():
    with pytest.raises(ValueError):
        sl.limit_steps({"a.pos": 1.0}, {"a.pos": 0.0}, 0.0)


def test_big_steps_counts_commands_over_threshold():
    cmds = [{"a.pos": 0.0, "g.pos": 0.0}, {"a.pos": 2.0, "g.pos": 50.0}, {"a.pos": 10.0, "g.pos": 50.0},
            {"a.pos": 10.0, "g.pos": 0.0}]
    assert sl.big_steps(cmds, exempt=frozenset({"g.pos"})) == 1      # only 2 -> 10; gripper moves don't count
    assert sl.big_steps(cmds) == 3
