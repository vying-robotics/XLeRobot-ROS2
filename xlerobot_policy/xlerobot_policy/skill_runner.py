"""Skill runner: learned skills as a ROS 2 action, start to rest, every run logged (docs/skill_runner.md).

    ros2 run xlerobot_policy skill_runner --ros-args -p skills_file:=<skills.yaml>

    /skills/run_skill   xlerobot_interfaces/action/RunSkill   planner, task sequencer
    /skills/run_<name>  std_srvs/Trigger                      Foxglove buttons: start a skill, return at once
    /skills/stop_skill  std_srvs/Trigger                      cancel the running skill: arms back to rest
    /skills/return_to_rest  std_srvs/Trigger                  after a hold ending: arms back to rest
    /skills/label_run   xlerobot_interfaces/srv/LabelRun      human verdict for the last run (skill_trials)
    /skills/run_status  xlerobot_interfaces/msg/SkillRun      latched status (text also on /skills/status)

One policy session (session.py: LeRobot rollout on xlerobot_ros robot) stays warm, a skill is a task text for it.
More policies: skills file's `sessions:` adds named sessions, and a skill with `session: <name>` runs on that one.
    Only one session is open at a time (it owns the cameras): runner switches when a skill needs another policy,
    closing the open one (its recording is finalized) and starting the other (~15-30 s on the Orin); the next run
    stays on whichever is open.
Run cycle: preconditions -> start -> done (arms moved more than moved_deg, then back near start pose and still,
    then skill's VLM question if set), stalled (still for stall_s away from rest: hovering after a missed grasp; or
    arms never moved moved_deg within start_s), timeout or cancel
    -> arms back to rest (reset; runner glides them home first, as LeRobot saves episode before its return move)
    -> result, one row per run in runs.csv
Hold ending (skill `ending: hold`, e.g. lifting the tray to carry it): done = arms moved,
    then still for hold_s away from rest (back still at rest = failed: not holding).
    Every ending stops policy where the arms are: episode saved, no return move, driver keeps the pose.
    Other skills are refused while arms hold away from rest;
        skills/return_to_rest (once person has taken item) glides them back and resets session;
        a hold skill with release_open > 0 first opens both grippers to that (percent) for release_s seconds,
        so a held item is let go before the arms move, not pulled out of closed fingers.
Continuing a hold (skill `from_hold: <hold skill>`, e.g. lower_tray after lift_tray):
    runs only while that skill holds, from held pose;
    no policy request within first_request_s (served policy): engine and its worker's wait logged,
        segment restarted once from hold (end + start, no return move): tray lowering stall,
        where client never asked for actions after the hold;
    done = arms settled back at hold skill's start pose (tray set down, released) -> usual reset, hold cleared.
    Any other outcome stops policy where arms are (no return move with the tray still gripped):
        still holding, skills/return_to_rest or hand-over as before.

runs.csv: outcome_source is auto (runner's verdict).
    Set it to human after checking a run's video (flywheel harvest) or label live with skill_trials (label_run service).
"""
from collections import deque
import csv
import math
from pathlib import Path
import threading
import time

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from xlerobot_interfaces.action import RunSkill
from xlerobot_interfaces.msg import SkillRun
from xlerobot_interfaces.srv import LabelRun
import yaml

DEFAULTS = {"timeout_s": 60.0, "min_run_s": 5.0, "still_window_s": 2.0, "still_deg": 3.0, "rest_deg": 5.0,
            "stall_s": 8.0, "answer_timeout_s": 15.0, "reset_timeout_s": 20.0, "require_docked": True,
            "moved_deg": 15.0, "start_s": 15.0, "glide_s": 3.0, "ending": "rest", "hold_s": 3.0,
            "from_hold": "", "release_open": 0.0, "release_s": 1.0, "first_request_s": 3.0}
GRIPPERS = ("left_arm_gripper", "right_arm_gripper")
STILL_JOINTS = [f"{side}_arm_{j}" for side in ("left", "right")
                for j in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")]   # grippers
                                                                                                        #   excluded


class SkillRunner(Node):
    def __init__(self, session_factory=None, **node_kwargs):
        super().__init__("skill_runner", **node_kwargs)
        self.declare_parameter("skills_file", "")
        self.declare_parameter("check_docked", True)            # false: skip the docked precondition (bench tests)
        self.declare_parameter("dock_xy", [0.0, 0.0])           # docked base_footprint in map: map's origin
                                                                #   when mapping starts docked (robot profile's
                                                                #   places.yaml dock_xy; pass it if yours differs)
        self.declare_parameter("docked_tolerance", 0.10)
        self.declare_parameter("runs_file", "")                  # default: runs.csv in recorded dataset,
                                                                 #   else ~/xlerobot_runs
        self.declare_parameter("engine_log_dir", "~/skill_runner_logs")   # LeRobot remote inference events
                                                                          #   (DEBUG) per session; "" = off
        spec = yaml.safe_load(Path(self.get_parameter("skills_file").value).read_text())["skill_runner"]
        self.defaults = {**DEFAULTS, **spec.get("defaults", {})}
        self.skills: dict[str, dict] = {name: {**self.defaults, **s} for name, s in spec["skills"].items()}
        self.sessions = {"default": spec["session"], **(spec.get("sessions") or {})}   # name -> {policy, args}
        unknown = {s["session"] for s in self.skills.values() if s.get("session", "default") not in self.sessions}
        if unknown:
            raise ValueError(f"skills name sessions not in the skills file: {', '.join(sorted(unknown))}")
        endings = {f"{n}: {s['ending']}" for n, s in self.skills.items() if s["ending"] not in ("rest", "hold")}
        if endings:
            raise ValueError(f"skill ending must be rest or hold: {', '.join(sorted(endings))}")
        bad = {f"{n}: {s['from_hold']}" for n, s in self.skills.items()
               if s["from_hold"]
               and (s["ending"] != "rest" or self.skills.get(s["from_hold"], {}).get("ending") != "hold")}
        if bad:
            raise ValueError(f"from_hold must name a hold skill, in a skill ending at rest: {', '.join(sorted(bad))}")

        self.cb = ReentrantCallbackGroup()
        self.busy = threading.Lock()
        self.stop_requested = threading.Event()
        self.reset_done = threading.Event()
        self.segment_ended = threading.Event()   # hold ending: policy stopped, episode saved, arms holding
        self.held: tuple[str, list[float]] | None = None   # (skill, its start pose) while arms hold away from rest
        self.answer: str | None = None
        self.answered = threading.Event()
        self.still = deque()      # (time, joint vector) over longest window any skill uses
        self.keep_s = max(max(sk["still_window_s"], sk["stall_s"], sk["hold_s"]) for sk in self.skills.values())
        self.phase, self.skill_name, self.last_outcome, self.started = "idle", "", "", 0.0
        self.last_run: dict | None = None   # runs.csv path and row time of last run, for label_run

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(SkillRun, "skills/run_status", latched)
        self.text_pub = self.create_publisher(String, "skills/status", latched)
        self.command_pub = self.create_publisher(JointState, "joint_commands", 10)   # glide home before save
        self.create_subscription(JointState, "joint_states", self.on_joint_states, qos_profile_sensor_data,
                                 callback_group=self.cb)
        ActionServer(self, RunSkill, "skills/run_skill", execute_callback=self.execute, goal_callback=self.on_goal,
                     cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=self.cb)
        self.client = ActionClient(self, RunSkill, "skills/run_skill", callback_group=self.cb)
        for name in self.skills:
            self.create_service(Trigger, f"skills/run_{name}", lambda req, res, n=name: self.on_trigger(n, res),
                                callback_group=self.cb)
        self.create_service(Trigger, "skills/stop_skill", self.on_stop, callback_group=self.cb)
        self.create_service(Trigger, "skills/return_to_rest", self.on_return_to_rest, callback_group=self.cb)
        self.create_service(LabelRun, "skills/label_run", self.on_label, callback_group=self.cb)

        self.make_session = session_factory or (
            lambda on_event, name="default": _lerobot_session(self.sessions[name], on_event,
                                                              self.engine_log(name)))
        self.session_name = "default"
        self.session = self.make_session(self.on_session_event, "default")
        self.publish_status()
        self.get_logger().info(f"skills: {', '.join(self.skills)}")

    # Inputs
    def on_session_event(self, event: str, text: str | None) -> None:
        if event == "reset_done" or event == "reset_skipped":
            self.reset_done.set()
        elif event == "segment_ended":
            self.segment_ended.set()
        elif event == "query_answered":
            self.answer = text or ""
            self.answered.set()

    def on_joint_states(self, msg: JointState) -> None:
        pos = dict(zip(msg.name, msg.position))
        if not all(j in pos for j in STILL_JOINTS):
            return
        now = time.monotonic()
        self.still.append((now, [math.degrees(pos[j]) for j in STILL_JOINTS]))
        while self.still and now - self.still[0][0] > self.keep_s:
            self.still.popleft()

    def map_xy(self, wait_s: float = 1.0) -> tuple[float, float] | None:
        """Robot's position in map (map -> base_footprint); None without localization. TF only for this lookup."""
        buf = Buffer()
        listener = TransformListener(buf, self)
        try:
            if not buf.can_transform("map", "base_footprint", rclpy.time.Time(), timeout=Duration(seconds=wait_s)):
                return None
            t = buf.lookup_transform("map", "base_footprint", rclpy.time.Time())
        except Exception:  # noqa: BLE001 - no localization yet
            return None
        finally:
            listener.unregister()
        return t.transform.translation.x, t.transform.translation.y

    def motion(self, window_s: float) -> float | None:
        """Largest range of any arm joint (deg) over last window_s seconds. None until window is covered."""
        samples = list(self.still)
        if len(samples) < 3 or samples[-1][0] - samples[0][0] < 0.9 * window_s:
            return None
        recent = [v for t, v in samples if t >= samples[-1][0] - window_s]
        return max(max(v[k] for v in recent) - min(v[k] for v in recent) for k in range(len(STILL_JOINTS)))

    def off_rest(self, rest: list[float] | None) -> float:
        """Largest distance of any arm joint (deg) from the run's start pose."""
        if rest is None or not self.still:
            return math.inf
        return max(abs(a - b) for a, b in zip(self.still[-1][1], rest))

    def settled(self, skill: dict, rest: list[float] | None) -> bool:
        """Done: back near the start (rest) pose and barely moving, as the demos end."""
        moving = self.motion(skill["still_window_s"])
        return moving is not None and moving < skill["still_deg"] and self.off_rest(rest) < skill["rest_deg"]

    def stalled(self, skill: dict, rest: list[float] | None) -> bool:
        """Stuck: barely moving for stall_s while away from rest (hovering after a missed grasp)."""
        moving = self.motion(skill["stall_s"])
        return (rest is not None and moving is not None and moving < skill["still_deg"]
                and self.off_rest(rest) >= skill["rest_deg"])

    def holding(self, skill: dict, rest: list[float] | None) -> bool:
        """Hold ending's done: barely moving for hold_s away from rest (tray lifted and held, as demos end)."""
        moving = self.motion(skill["hold_s"])
        return (rest is not None and moving is not None and moving < skill["still_deg"]
                and self.off_rest(rest) >= skill["rest_deg"])

    # Services
    def on_trigger(self, name: str, res):
        if self.busy.locked():
            res.success, res.message = False, f"busy: {self.skill_name} running"
            return res
        self.client.send_goal_async(RunSkill.Goal(skill=name, record=True))
        res.success, res.message = True, f"{name} started (result on skills/run_status)"
        return res

    def on_stop(self, _req, res):
        self.stop_requested.set()
        res.success, res.message = True, "stop requested" if self.busy.locked() else "no skill running"
        return res

    def on_return_to_rest(self, _req, res):
        """Arms back to rest after hold ending, once person has taken the item.

        Opens grippers first if skill says so (release_open), glides arms to run's start pose,
            then resets session (LeRobot's return to its initial pose, grippers too).
        """
        if not self.busy.acquire(blocking=False):
            res.success, res.message = False, f"busy: {self.skill_name} running"
            return res
        try:
            if self.held is None:
                res.success, res.message = True, "not holding: arms at rest"
                return res
            name, rest = self.held
            skill = self.skills[name]
            self.phase = "resetting"
            self.publish_status(f"{name}: returning to rest")
            if skill["release_open"] > 0:
                self.open_grippers(skill["release_open"], skill["release_s"])
            self.glide_home(rest, skill["glide_s"])
            self.reset_done.clear()
            if self.session.reset() and self.reset_done.wait(skill["reset_timeout_s"]):
                self.held = None
                res.success, res.message = True, "arms back at rest"
            else:
                res.success, res.message = False, "arms did not report back at rest"
            self.phase = "idle"
            self.publish_status(f"{name}: {res.message}")
        finally:
            self.busy.release()
        return res

    def on_label(self, req, res):
        """Rewrite last run's runs.csv row with the human verdict. Runner's own verdict stays in detail."""
        if self.busy.locked():
            res.success, res.message = False, f"{self.skill_name} is still running"
        elif self.last_run is None:
            res.success, res.message = False, "no run to label yet"
        elif req.outcome not in ("succeeded", "failed", "discarded"):
            res.success, res.message = False, f"outcome must be succeeded, failed or discarded, not '{req.outcome}'"
        else:
            path = Path(self.last_run["path"])
            with open(path, newline="") as f:
                rows = list(csv.DictReader(f))
            row = next((r for r in reversed(rows) if r["time"] == self.last_run["time"]), None)
            if row is None:
                res.success, res.message = False, f"last run not found in {path}"
                return res
            runner = f"runner: {row['outcome']}" + (f" ({row['detail']})" if row["detail"] else "")
            row.update(outcome=req.outcome, outcome_source="human",
                       detail=f"{req.note} | {runner}" if req.note else runner)
            with open(path, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0]))
                w.writeheader()
                w.writerows(rows)
            res.success, res.message = True, f"{row['skill']} episode {row['episode']}: {req.outcome}"
            self.publish_status(f"{row['skill']}: {req.outcome} (human)" + (f", {req.note}" if req.note else ""))
        return res

    def on_goal(self, goal) -> GoalResponse:
        return GoalResponse.REJECT if self.busy.locked() else GoalResponse.ACCEPT

    # Run cycle
    def execute(self, goal_handle):
        with self.busy:
            self.stop_requested.clear()
            goal = goal_handle.request
            result = self.run(goal_handle, goal)
            self.last_outcome, self.phase = result.outcome, "idle"
            self.publish_status(f"{goal.skill}: {result.outcome}" + (f" ({result.detail})" if result.detail else ""))
            self.log_run(goal, result)

            if result.outcome == "succeeded":
                goal_handle.succeed()
            elif result.outcome == "canceled" and goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:   # refused, timeout, failed, or stopped via skills/stop_skill (outcome says which)
                goal_handle.abort()
            return result

    def run(self, goal_handle, goal) -> RunSkill.Result:
        result = RunSkill.Result(episode=-1)
        skill = self.skills.get(goal.skill)
        self.skill_name, self.started = goal.skill, time.monotonic()
        refusal = self.refusal(goal, skill)
        if refusal:
            result.outcome, result.detail = "refused", refusal
            return result

        task = goal.task or skill["task"]
        timeout = goal.timeout_s or skill["timeout_s"]
        needed = skill.get("session", "default")
        if needed != self.session_name:
            self.set_phase("switching", goal_handle)
            error = self.switch_session(needed)
            if error:
                result.outcome, result.detail = "failed", error
                return result
            self.started = time.monotonic()   # the run's clock starts once its policy is up
        self.set_phase("running", goal_handle)
        saved_before = self.session.episodes_recorded()   # this run's episode is the next one (-1: not recording)
        if not self.session.start(task):
            result.outcome, result.detail = "failed", f"session refused task '{task}'"
            return result

        outcome, detail, last_answer = "", "", ""
        rest = list(self.still[-1][1]) if self.still else None   # runs start at rest (previous run's reset)
        moved = False   # arms got moved_deg away from rest: only then can settling back count as done
        from_hold = self.held is not None   # refusal(): only a skill continuing this hold gets here while holding
        if from_hold:
            rest, moved = list(self.held[1]), True   # starts away from rest: back at the hold skill's start = done
        hold = skill["ending"] == "hold"
        requests, restarted = (self.session.requests() if from_hold else -1), False
        while not outcome:
            time.sleep(0.1)
            if rest is None and self.still:   # no joint state before the start: first one after it (arms still at rest)
                rest = list(self.still[0][1])
            moved = moved or (rest is not None and bool(self.still) and self.off_rest(rest) >= skill["moved_deg"])
            elapsed = time.monotonic() - self.started
            if goal_handle.is_cancel_requested or self.stop_requested.is_set():
                outcome = "canceled"
            elif self.session.failed:
                outcome, detail = "failed", self.session.failed.strip().splitlines()[-1]
            elif requests >= 0 and elapsed > skill["first_request_s"]:
                if self.session.requests() > requests:
                    requests = -1   # policy asked for actions: carry on
                else:
                    self.get_logger().warning(f"{goal.skill}: no policy request {elapsed:.1f} s after start from "
                                              f"the hold: {self.session.diagnose()}")
                    requests = -1
                    if not restarted:
                        restarted = True
                        saved_before, error = self.restart_from_hold(skill, task, saved_before)
                        if error:
                            outcome, detail = "failed", error
                        else:
                            requests = self.session.requests()
                            self.started = time.monotonic()
            elif elapsed > timeout:
                outcome = "timeout"
            elif not moved:
                if elapsed > skill["start_s"]:   # a slow start is not "done": still at rest is no result
                    outcome, detail = "stalled", f"arms never left rest in {skill['start_s']:.0f} s"
            elif hold and elapsed > skill["min_run_s"] and self.holding(skill, rest):
                confirmed, last_answer = self.confirm(skill, goal_handle)
                if confirmed:
                    outcome, detail = "succeeded", "holding"
                else:
                    self.still.clear()   # not done yet: wait for arms to hold still again
                    self.set_phase("running", goal_handle)
            elif not hold and elapsed > skill["min_run_s"] and self.stalled(skill, rest):
                outcome, detail = "stalled", f"no motion for {skill['stall_s']:.0f} s away from rest"
            elif hold and elapsed > skill["min_run_s"] and self.settled(skill, rest):
                outcome, detail = "failed", "back at rest: not holding"
            elif elapsed > skill["min_run_s"] and self.settled(skill, rest):
                confirmed, last_answer = self.confirm(skill, goal_handle)
                if confirmed:
                    outcome = "succeeded"
                else:
                    self.still.clear()   # not done yet: wait for the arms to settle again
                    self.set_phase("running", goal_handle)
            self.feedback(goal_handle, last_answer)

        accepted = False
        keep_holding = from_hold and outcome != "succeeded"   # not set down: don't move home with tray gripped
        if (hold or keep_holding) and not self.session.failed:   # stop where arms are, no return move
            self.set_phase("stopping", goal_handle)
            self.segment_ended.clear()
            accepted = self.session.end()   # pauses policy at once; LeRobot saves, then holds the pose
            if not (accepted and self.segment_ended.wait(skill["reset_timeout_s"])):
                outcome, detail = "failed", "policy did not stop"
            if hold and rest is not None and self.off_rest(rest) >= skill["rest_deg"]:
                self.held = (goal.skill, rest)   # other skills refused until skills/return_to_rest
            # keep_holding: self.held stays (hold skill and its start pose)
        elif outcome != "failed":   # every other ending returns arms to rest
            self.set_phase("resetting", goal_handle)
            self.reset_done.clear()
            accepted = self.session.reset()   # pauses policy at once; LeRobot then saves, then moves home
            if accepted and rest is not None and self.off_rest(rest) >= skill["rest_deg"]:
                self.glide_home(rest, skill["glide_s"])   # arm doesn't hang over table while the run saves
            if not (accepted and self.reset_done.wait(skill["reset_timeout_s"])):
                outcome, detail = "failed", "arms did not report back at rest"
            elif from_hold:
                self.held = None   # set down and back at rest
        result.outcome, result.detail = outcome, detail or last_answer
        result.duration_s = time.monotonic() - self.started
        result.episode = self.episode_index(goal, saved_before, accepted)
        return result

    def restart_from_hold(self, skill: dict, task: str, saved_before: int) -> tuple[int, str]:
        """Stop a from_hold segment that got no policy request and start it again, still holding (no return move).

        Returns this run's episode base (the stopped segment saves an episode of its own) and "" or why it failed.
        """
        self.segment_ended.clear()
        if not (self.session.end() and self.segment_ended.wait(skill["reset_timeout_s"])):
            return saved_before, "policy did not stop for the restart"
        saved = self.session.episodes_recorded()
        if not self.session.start(task):
            return saved, f"session refused task '{task}' on the restart"
        self.get_logger().info(f"{self.skill_name}: segment restarted from the hold")
        return (saved if saved_before >= 0 else saved_before), ""

    def engine_log(self, session: str) -> str:
        """Per-session file for LeRobot's remote inference events, "" when engine_log_dir is off or missing."""
        folder = Path(self.get_parameter("engine_log_dir").value).expanduser()
        if not self.get_parameter("engine_log_dir").value or not folder.is_dir():
            return ""
        return str(folder / f"engine_{session}_{time.strftime('%Y%m%d_%H%M%S')}.log")

    def episode_index(self, goal, saved_before: int, save_requested: bool) -> int:
        """Return run's episode: the one saved after saved_before episodes, also while its save is still running.

        Counting after run (total - 1) gave the previous run's episode when reset timed out before save finished.
        """
        if not goal.record or saved_before < 0:
            return -1
        if self.session.episodes_recorded() > saved_before or save_requested:
            return saved_before
        return -1

    def open_grippers(self, percent: float, seconds: float) -> None:
        """Command both grippers open to percent (driver's 0-100 opening; ROS units 0-1) for seconds, at 30 Hz."""
        msg = JointState(name=list(GRIPPERS), position=[min(1.0, max(0.0, percent / 100.0))] * len(GRIPPERS))
        for _ in range(max(1, int(seconds * 30))):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.command_pub.publish(msg)
            time.sleep(1 / 30)

    def glide_home(self, rest: list[float], seconds: float) -> None:
        """Move arm joints from where they are to run's start pose (smoothstep, 30 Hz), grippers left as they are.

        Runs after session.reset() paused policy: LeRobot saves episode before its own return move,
            and nothing commands the arms meanwhile.
        """
        time.sleep(0.3)   # policy's last action out before the first glide command
        start = list(self.still[-1][1])
        steps = max(1, int(seconds * 30))
        for i in range(1, steps + 1):
            a = i / steps
            a = a * a * (3 - 2 * a)
            msg = JointState(name=list(STILL_JOINTS),
                             position=[math.radians(s + a * (r - s)) for s, r in zip(start, rest)])
            msg.header.stamp = self.get_clock().now().to_msg()
            self.command_pub.publish(msg)
            time.sleep(1 / 30)

    def switch_session(self, name: str) -> str:
        """Close open policy session and start the named one; "" or why it didn't start (previous reopened)."""
        previous, start = self.session_name, time.monotonic()
        self.publish_status(f"switching policy: {self.sessions[previous].get('policy', previous)} -> "
                            f"{self.sessions[name].get('policy', name)}")
        self.session.close()

        try:
            self.session = self.make_session(self.on_session_event, name)
        except Exception as e:  # noqa: BLE001 - policy or cameras didn't come up: go back to the previous session
            self.get_logger().error(f"session {name} didn't start: {e}")
            self.session = self.make_session(self.on_session_event, previous)
            return f"policy session '{name}' didn't start: {e}"

        self.session_name = name
        self.get_logger().info(f"switched to session {name} in {time.monotonic() - start:.1f} s")
        return ""

    def refusal(self, goal, skill) -> str:
        if skill is None:
            return f"unknown skill '{goal.skill}' (skills: {', '.join(self.skills)})"
        if self.session.failed:
            return "policy session failed: restart the skill runner"
        if self.held is not None and skill["from_hold"] != self.held[0]:
            return f"arms holding after {self.held[0]}: take the item, then skills/return_to_rest"
        if self.held is None and skill["from_hold"]:
            return f"{goal.skill} continues {skill['from_hold']}'s hold: arms aren't holding"
        if skill["require_docked"] and self.get_parameter("check_docked").value:
            xy = self.map_xy()
            if xy is None:
                return "not docked: no map pose (localization running?)"
            dx, dy = (a - b for a, b in zip(xy, self.get_parameter("dock_xy").value))
            if math.hypot(dx, dy) > self.get_parameter("docked_tolerance").value:
                return f"not docked: {100 * math.hypot(dx, dy):.0f} cm from the dock"
        return ""

    def confirm(self, skill, goal_handle) -> tuple[bool, str]:
        """Arms are still: done, unless the skill's VLM question says otherwise."""
        question = skill.get("done_check")
        if not question:
            return True, ""
        self.set_phase("confirming", goal_handle)
        self.answered.clear()
        queued = self.session.ask(question)

        if queued != "queued":
            return True, f"done check unavailable ({queued})"
        if not self.answered.wait(skill["answer_timeout_s"]):
            return True, "done check timed out"
        answer = self.answer or ""
        return answer.strip().lower().startswith("yes"), answer

    # Status and logs
    def set_phase(self, phase: str, goal_handle=None) -> None:
        self.phase = phase
        self.publish_status()
        if goal_handle is not None:
            self.feedback(goal_handle, "")

    def feedback(self, goal_handle, last_answer: str) -> None:
        goal_handle.publish_feedback(RunSkill.Feedback(phase=self.phase, elapsed_s=time.monotonic() - self.started,
                                                       last_answer=last_answer))

    def publish_status(self, text: str = "") -> None:
        msg = SkillRun(skill=self.skill_name, phase=self.phase,
                       outcome=self.last_outcome if self.phase == "idle" else "",
                       elapsed_s=float(time.monotonic() - self.started) if self.started else 0.0)
        msg.stamp = self.get_clock().now().to_msg()
        self.status_pub.publish(msg)
        if text:
            self.get_logger().info(text)
            self.text_pub.publish(String(data=text))

    def log_run(self, goal, result) -> None:
        path = self.get_parameter("runs_file").value or getattr(self.session, "runs_file", "") or \
            str(Path.home() / "xlerobot_runs" / "runs.csv")
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        new = not Path(path).exists()
        with open(path, "a", newline="") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["time", "skill", "task", "outcome", "outcome_source", "duration_s", "episode", "detail"])
            now = time.strftime("%Y-%m-%d %H:%M:%S")
            w.writerow([now, goal.skill, goal.task or self.skills.get(goal.skill, {}).get("task", ""),
                        result.outcome, "auto", f"{result.duration_s:.1f}", result.episode, result.detail])
        self.last_run = {"path": path, "time": now}

    def close(self) -> None:
        self.session.close()


def _lerobot_session(spec: dict, on_event, engine_log: str = ""):
    """spec: a skills-file session ({policy, args, encode_after_run (default true: video encoded after each run)})."""
    from xlerobot_policy.session import LeRobotSession
    return LeRobotSession(spec["args"], on_event, encode_after_run=spec.get("encode_after_run", True),
                          engine_log=engine_log)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = SkillRunner()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
