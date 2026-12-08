"""Skill trials: run a skill again and again and label each run live, like lerobot-record's keyboard flow.

    ros2 run xlerobot_policy skill_trials place_bucket --trials 10
    ros2 run xlerobot_policy skill_trials tidy_orange_pen --trials 5 --no-record   # dry runs

Needs the skill runner running (skill_runner). Keys, in this terminal (works over ssh):
    Enter    layout placed: start the trial
    x        stop the running trial (arms back to rest)
    q        quit (between trials)
After each run:
    s / f    success / failure
    d        discard: layout was wrong, the trial is run again and doesn't count
    Enter    skip: keep the runner's auto label, to check later in a bulk review
    then (after s / f / d) an optional note (failure mode, e.g. "no grasp", "tray shifted") and Enter

Verdicts go to the skill runner's label_run service, which rewrites the run's runs.csv row (outcome_source human).
"""
import argparse
from collections.abc import Callable
import select
import sys
import termios
import threading
import time
import tty

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger
from xlerobot_interfaces.action import RunSkill
from xlerobot_interfaces.srv import LabelRun

VERDICTS = {"s": "succeeded", "f": "failed", "d": "discarded"}


class Terminal:
    """Single keys without Enter (cbreak mode) plus whole lines for notes; restores the terminal on exit."""

    def __enter__(self):
        self.fd = sys.stdin.fileno()
        self.saved = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        return self

    def __exit__(self, *exc):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.saved)

    def key(self, timeout: float | None = None) -> str | None:
        """Next key pressed, or None after timeout seconds."""
        ready, _, _ = select.select([sys.stdin], [], [], timeout)
        return sys.stdin.read(1) if ready else None

    def line(self, prompt: str) -> str:
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.saved)
        try:
            return input(prompt).strip()
        finally:
            tty.setcbreak(self.fd)


class Trials:
    """Trial loop against the skill runner; key, line and out are injectable for tests."""

    def __init__(self, node: Node, skill: str, trials: int, task: str = "", record: bool = True,
                 key: Callable[[float | None], str | None] | None = None, line: Callable[[str], str] | None = None,
                 out: Callable[[str], None] = print):
        self.node, self.skill, self.trials, self.task, self.record = node, skill, trials, task, record
        self.key, self.line, self.out = key, line, out
        self.client = ActionClient(node, RunSkill, "skills/run_skill")
        self.label = node.create_client(LabelRun, "skills/label_run")
        self.stop = node.create_client(Trigger, "skills/stop_skill")
        self.tally = {"succeeded": 0, "failed": 0, "discarded": 0, "skipped": 0}

    def wait(self, future, poll: Callable[[], None] | None = None):
        while not future.done():
            if poll:
                poll()
            time.sleep(0.05)
        return future.result()

    def run(self) -> dict:
        if not (self.client.wait_for_server(timeout_sec=10.0) and self.label.wait_for_service(timeout_sec=10.0)):
            raise SystemExit("skill runner not found: start skill_runner first")
        done = 0
        while done < self.trials:
            self.out(f"\nTrial {done + 1}/{self.trials} ({self.skill}): place the layout, Enter = start, q = quit")
            k = self.key(None)
            while k not in ("\n", "\r", "q"):
                k = self.key(None)
            if k == "q":
                break
            result = self.run_one()
            if result is None:
                continue
            self.out(f"  runner: {result.outcome} in {result.duration_s:.0f} s, episode {result.episode}"
                     + (f" ({result.detail})" if result.detail else ""))
            if result.outcome == "refused":
                self.out("  refused: fix the cause, then press Enter")
                continue
            verdict = self.ask_verdict()
            if verdict is None:
                self.out(f"  skipped: runner's label ({result.outcome}, auto) kept for bulk review")
                self.tally["skipped"] += 1
                done += 1
                continue
            note = self.line("  note (optional, Enter to skip): ")
            reply = self.wait(self.label.call_async(LabelRun.Request(outcome=verdict, note=note)))
            self.out(f"  labelled: {reply.message}" if reply.success else f"  NOT labelled: {reply.message}")
            self.tally[verdict] += 1
            done += verdict != "discarded"
        counted = self.tally["succeeded"] + self.tally["failed"]
        self.out(f"\n{self.skill}: {self.tally['succeeded']}/{counted} labelled runs succeeded"
                 + (f", {self.tally['skipped']} skipped (auto labels, review later)" if self.tally["skipped"] else "")
                 + (f", {self.tally['discarded']} discarded" if self.tally["discarded"] else ""))
        return self.tally

    def run_one(self):
        goal = RunSkill.Goal(skill=self.skill, task=self.task, record=self.record)
        handle = self.wait(self.client.send_goal_async(goal, feedback_callback=self.show))
        if not handle.accepted:
            self.out("  goal rejected (runner busy?)")
            return None
        self.out("  running: x = stop")
        stopping = threading.Event()

        def poll():
            if not stopping.is_set() and self.key(0.0) == "x":
                stopping.set()
                self.stop.call_async(Trigger.Request())
                self.out("\n  stop requested: arms back to rest")
        result = self.wait(handle.get_result_async(), poll).result
        self.out("")
        return result

    def show(self, msg) -> None:
        fb = msg.feedback
        sys.stdout.write(f"\r  {fb.phase:<11} {fb.elapsed_s:5.1f} s ")
        sys.stdout.flush()

    def ask_verdict(self) -> str | None:
        """Read verdict s / f / d, or None for Enter (skip: auto label stays)."""
        self.out("  verdict: s = success, f = failure, d = discard (redo), Enter = skip (label later)")
        k = self.key(None)
        while k not in VERDICTS and k not in ("\n", "\r"):
            k = self.key(None)
        return VERDICTS.get(k)


def main(args: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("skill", help="skill name from skills.yaml (place_bucket, tidy_orange_pen, ...)")
    parser.add_argument("--trials", type=int, default=10, help="trials that count (discarded ones are redone)")
    parser.add_argument("--task", default="", help="another trained instruction instead of the skill's own")
    parser.add_argument("--no-record", action="store_true", help="dry runs: no flywheel episodes")
    opts = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:] if args is None else args)

    rclpy.init()
    node = rclpy.create_node("skill_trials")
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        with Terminal() as term:
            Trials(node, opts.skill, opts.trials, opts.task, not opts.no_record, term.key, term.line).run()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
