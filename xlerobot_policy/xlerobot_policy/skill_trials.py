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

Plan mode: trial plan (YAML) for evaluations, e.g. blind A/B of two policies on the same layouts:
    ros2 run xlerobot_policy skill_trials --plan tidy_ab.yaml --log-commands ~/trials/cmd
    ros2 run xlerobot_policy skill_trials --plan tidy_ab.yaml --from 7       # resume at trial 7

    name: tidy_ab                   # scores: ~/xlerobot_runs/trials_<name>.csv (or --scores)
    blind: true                     # prompts don't name the skill (the scores file does)
    layouts:                        # id -> what to place, shown before each trial
      L1: white eraser at left zone mark 1; cup at its mark
    trials:                         # in run order: {skill, layout, kind: score | warmup, task}
      - {skill: white_eraser_a, layout: L1}
    pairs:                          # or generated: every layout once per skill, first skill alternating per layout
      skills: [white_eraser_a, white_eraser_b]
      layouts: [L1, L2, L3]
      warmup: L1                    # optional: one unscored warm-up per skill first

    Each trial: layout shown, Enter = start; after the run s / f / d (no skip), tags (behaviour words such as
        off_target, wrong_arm, no_grasp) and an optional note. A discard runs the same trial again. Warm-ups are
        labelled discarded ("warm-up") in runs.csv, so a harvest skips them. One row per run in the scores file;
        --log-commands saves each run's /joint_commands (time, name=position rad) for smoothness numbers.
"""
import argparse
from collections import Counter
from collections.abc import Callable
import csv
from datetime import datetime
from pathlib import Path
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
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from xlerobot_interfaces.action import RunSkill
from xlerobot_interfaces.srv import LabelRun
import yaml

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


def expand_plan(spec: dict, default_name: str = "trials") -> dict:
    """Plan spec (YAML contents) -> {name, blind, layouts, trials: [{skill, layout, kind, task}]}, checked."""
    layouts = {str(k): str(v) for k, v in (spec.get("layouts") or {}).items()}
    trials = [dict(t) for t in spec.get("trials") or []]
    pairs = spec.get("pairs")
    if pairs:
        skills = list(pairs["skills"])
        if pairs.get("warmup"):
            trials += [{"skill": s, "layout": str(pairs["warmup"]), "kind": "warmup"} for s in skills]
        for i, layout in enumerate(pairs["layouts"]):
            trials += [{"skill": s, "layout": str(layout)} for s in (skills if i % 2 == 0 else skills[::-1])]

    if not trials:
        raise ValueError("plan has no trials (give trials: or pairs:)")

    for t in trials:
        t.setdefault("kind", "score")
        t["layout"] = str(t.get("layout", ""))
        if "skill" not in t or t["kind"] not in ("score", "warmup"):
            raise ValueError(f"bad trial {t}: needs a skill, kind score or warmup")
        if layouts and t["layout"] and t["layout"] not in layouts:
            raise ValueError(f"trial {t} names layout {t['layout']}, not in layouts")
    return {"name": str(spec.get("name", default_name)), "blind": bool(spec.get("blind", False)),
            "layouts": layouts, "trials": trials}


SCORE_FIELDS = ["trial", "time", "kind", "layout", "skill", "verdict", "tags", "note", "runner_outcome",
                "runner_detail", "duration_s", "episode", "commands_file"]


class PlanTrials(Trials):
    """Trials from a plan: layouts, several skills, blind A/B, tags, a scores file, resume, command logs."""

    def __init__(self, node: Node, plan: dict, scores: Path, start: int = 1, log_dir: Path | None = None,
                 key: Callable[[float | None], str | None] | None = None, line: Callable[[str], str] | None = None,
                 out: Callable[[str], None] = print):
        super().__init__(node, "", len(plan["trials"]), key=key, line=line, out=out)
        self.plan, self.scores, self.start, self.log_dir = plan, scores, start, log_dir
        self.commands: list | None = None
        self.counts: Counter = Counter()
        if log_dir is not None:
            log_dir.mkdir(parents=True, exist_ok=True)
            node.create_subscription(JointState, "joint_commands", self.on_command, 100)

    def on_command(self, msg: JointState) -> None:
        if self.commands is not None:
            self.commands.append((time.monotonic(), list(msg.name), list(msg.position)))

    def run(self) -> Counter:
        if not (self.client.wait_for_server(timeout_sec=10.0) and self.label.wait_for_service(timeout_sec=10.0)):
            raise SystemExit("skill runner not found: start skill_runner first")
        trials, n, attempt = self.plan["trials"], self.start, 1
        while n <= len(trials):
            t = trials[n - 1]
            who = "" if self.plan["blind"] else f" ({t['skill']})"
            warm = " WARM-UP, not scored" if t["kind"] == "warmup" else ""
            where = f"{t['layout']}: {self.plan['layouts'].get(t['layout'], '')}".strip(": ")
            self.out(f"\nTrial {n}/{len(trials)}{warm}{who}" + (f"\n  layout {where}" if where else "")
                     + "\n  place it, Enter = start, q = quit")
            k = self.key(None)

            while k not in ("\n", "\r", "q"):
                k = self.key(None)

            if k == "q":
                break
            self.skill, self.task, self.record = t["skill"], t.get("task", ""), True
            self.commands = [] if self.log_dir is not None else None
            result = self.run_one()
            commands_file = self.save_commands(n, attempt)

            if result is None:
                continue
            self.out(f"  runner: {result.outcome} in {result.duration_s:.0f} s"
                     + (f" ({result.detail})" if result.detail else ""))
            if result.outcome == "refused":
                self.out("  refused: fix the cause, then press Enter")
                continue
            if t["kind"] == "warmup":
                verdict, tags, note = "discarded", "", "warm-up (not scored)"
            else:
                verdict = self.ask_verdict()
                while verdict is None:
                    self.out("  a plan trial needs a verdict: s, f or d")
                    verdict = self.ask_verdict()
                tags = "" if verdict == "discarded" else self.line("  tags (behaviour words, Enter for none): ")
                note = self.line("  note (optional, Enter to skip): ")

            label = "; ".join(x for x in (f"tags: {tags}" if tags else "", note) if x)
            reply = self.wait(self.label.call_async(LabelRun.Request(outcome=verdict, note=label)))
            if not reply.success:
                self.out(f"  NOT labelled in runs.csv: {reply.message}")

            self.write_row(n, t, verdict, tags, note, result, commands_file)
            if t["kind"] == "score":
                self.counts[(t["skill"], verdict)] += 1
            if verdict == "discarded" and t["kind"] == "score":
                attempt += 1   # same trial again
                continue
            n, attempt = n + 1, 1
        self.summary()
        return self.counts   # (skill, verdict) -> runs; 0 for none

    def save_commands(self, n: int, attempt: int) -> str:
        if self.commands is None:
            return ""
        redo = "" if attempt == 1 else f"_redo{attempt - 1}"
        path = self.log_dir / f"{self.plan['name']}_{n:02d}{redo}_cmd.txt"
        path.write_text("\n".join(f"{t:.4f} " + " ".join(f"{k}={v:.5f}" for k, v in zip(names, pos))
                                  for t, names, pos in self.commands))
        self.commands = None
        return str(path)

    def write_row(self, n, t, verdict, tags, note, result, commands_file) -> None:
        new = not self.scores.exists()
        self.scores.parent.mkdir(parents=True, exist_ok=True)
        with open(self.scores, "a", newline="") as f:
            w = csv.DictWriter(f, fieldnames=SCORE_FIELDS)
            if new:
                w.writeheader()
            w.writerow({"trial": n, "time": datetime.now().isoformat(timespec="seconds"), "kind": t["kind"],
                        "layout": t["layout"], "skill": t["skill"], "verdict": verdict, "tags": tags, "note": note,
                        "runner_outcome": result.outcome, "runner_detail": result.detail,
                        "duration_s": f"{result.duration_s:.1f}", "episode": result.episode,
                        "commands_file": commands_file})

    def summary(self) -> None:
        skills = sorted({s for s, _ in self.counts})
        if not skills:
            return
        self.out("\nResults" + (" (skills revealed)" if self.plan["blind"] else "") + f", scores in {self.scores}:")
        for s in skills:
            ok, bad, redo = (self.counts[(s, v)] for v in ("succeeded", "failed", "discarded"))
            self.out(f"  {s}: {ok}/{ok + bad} succeeded" + (f", {redo} discarded" if redo else ""))


def main(args: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("skill", nargs="?", help="skill name from skills.yaml (place_bucket, tidy_orange_pen, ...)")
    parser.add_argument("--plan", help="trial plan YAML (layouts, skills, blind A/B): see above")
    parser.add_argument("--from", dest="start", type=int, default=1, help="plan mode: start at this trial")
    parser.add_argument("--scores", help="plan mode: scores CSV (default ~/xlerobot_runs/trials_<name>.csv)")
    parser.add_argument("--log-commands", help="plan mode: folder for each run's /joint_commands log")
    parser.add_argument("--trials", type=int, default=10, help="trials that count (discarded ones are redone)")
    parser.add_argument("--task", default="", help="another trained instruction instead of the skill's own")
    parser.add_argument("--no-record", action="store_true", help="dry runs: no flywheel episodes")
    opts = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:] if args is None else args)
    if bool(opts.skill) == bool(opts.plan):
        parser.error("give a skill or --plan")
    plan = expand_plan(yaml.safe_load(Path(opts.plan).read_text()), Path(opts.plan).stem) if opts.plan else None

    rclpy.init()
    node = rclpy.create_node("skill_trials")
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        with Terminal() as term:
            if plan:
                default = Path.home() / "xlerobot_runs" / f"trials_{plan['name']}.csv"
                scores = Path(opts.scores).expanduser() if opts.scores else default
                log_dir = Path(opts.log_commands).expanduser() if opts.log_commands else None
                PlanTrials(node, plan, scores, opts.start, log_dir, term.key, term.line).run()
            else:
                Trials(node, opts.skill, opts.trials, opts.task, not opts.no_record, term.key, term.line).run()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
