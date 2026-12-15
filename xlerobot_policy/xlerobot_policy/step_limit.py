"""Per-joint cap on how far an arm command moves from the one before (smooth seams between action chunks).

Served chunk mode replaces the queued actions with a new chunk at aligned time;
        where two chunks disagree the command jumps.
    The driver bounds each write to 15 deg from measured position,
        so such a jump still arrives as a few 15 deg lurches.
    Capping each command's change from previous command turns it into a ramp
        (8 deg per tick at 30 Hz: 62 deg in 0.27 s) while normal motion (p95 3-6 deg per frame) passes.
No ROS here, so it tests anywhere (test/test_step_limit.py).
"""
from itertools import pairwise


def limit_steps(target: dict[str, float], reference: dict[str, float], max_step: float,
                exempt: frozenset[str] = frozenset()) -> dict[str, float]:
    """Target with each joint moved at most max_step from reference.

    Joints in exempt (grippers: a grasp should close at once) or without a reference pass unchanged.
    """
    if max_step <= 0:
        raise ValueError(f"max_step must be positive, not {max_step}")
    out = {}
    for name, value in target.items():
        ref = reference.get(name)
        out[name] = value if name in exempt or ref is None else min(max(value, ref - max_step), ref + max_step)
    return out


def big_steps(commands: list[dict[str, float]], threshold: float = 3.15, exempt: frozenset[str] = frozenset()) -> int:
    """Commands where any non-exempt joint moved more than threshold from command before."""
    count = 0
    for before, after in pairwise(commands):
        if any(abs(after[n] - before[n]) > threshold for n in after if n in before and n not in exempt):
            count += 1
    return count
