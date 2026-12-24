"""Skill runner run cycle against the mock driver, with a fake policy session (no LeRobot policy, no hardware)."""
import csv
from math import radians
from pathlib import Path
import tempfile
import threading
import time
import unittest

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from xlerobot_driver.driver_node import XLeRobotDriver
from xlerobot_interfaces.action import RunSkill
from xlerobot_policy.skill_runner import SkillRunner, STILL_JOINTS

SKILLS = """
skill_runner:
  session: {args: []}
  sessions:
    tidy: {policy: tidy_v2, args: []}
  defaults: {min_run_s: 0.5, still_window_s: 0.5, still_deg: 1.0, rest_deg: 3.0, stall_s: 1.5, answer_timeout_s: 2.0,
      reset_timeout_s: 2.0, moved_deg: 5.0, start_s: 1.5, glide_s: 0.3}
  skills:
    place_bucket: {task: Lift bucket, timeout_s: 5.0, done_check: 'Is the bucket in the tray?'}
    no_check: {task: Put the spoon in the cup, timeout_s: 5.0}
    slow: {task: Never settles, timeout_s: 1.5}
    stuck: {task: Gets stuck, timeout_s: 6.0}
    still_start: {task: Never moves, timeout_s: 5.0}
    tidy_eraser: {task: Put the eraser in the cup, timeout_s: 5.0, session: tidy}
    lift_tray: {task: Lifts and holds, timeout_s: 6.0, ending: hold, hold_s: 1.0, release_open: 30, release_s: 0.3}
    lift_drops: {task: Put the spoon in the cup, timeout_s: 5.0, ending: hold}
    lower_tray: {task: Lowers and releases, timeout_s: 6.0, from_hold: lift_tray}
    lower_stuck: {task: Gets stuck, timeout_s: 6.0, from_hold: lift_tray}
    lower_quick: {task: Lowers and releases, timeout_s: 4.0, from_hold: lift_tray, first_request_s: 0.5}
"""


class FakeSession:
    """Moves left elbow while 'running' (via joint_commands) and returns it to start, answers done checks from a script.

    "Gets stuck" moves elbow 20 deg away and holds it there (stall). "Never settles", keeps moving.
    "Never moves" keeps arms at start pose (a policy that doesn't get going).
    "Lifts and holds" moves as "Gets stuck" (a hold skill: tray lifted and held); end() leaves the arms there.
    "Lowers and releases" brings elbow back from where it is to start pose (continues a hold: tray set down).
    silent_starts: that many next starts send no policy request and don't move (tray lowering stall).
    """

    def __init__(self, node, on_event, name="default"):
        self.on_event, self.answers, self.tasks, self.name, self.closed = on_event, [], [], name, False
        self.pub = node.create_publisher(JointState, "joint_commands", 10)
        self.moving = threading.Event()
        self.move_s = 1.0
        threading.Thread(target=self.loop, daemon=True).start()
        self.failed = None
        self.runs_file = ""
        self.episodes = -1                          # episodes saved (-1: not recording)
        self.reset_s, self.save_s = 0.2, 0.1        # reset_done and episode save arrive after these
        self.sent, self.silent, self.silent_starts, self.ends = 0, False, 0, 0   # policy requests, stall script

    def loop(self):
        angle, step = 0.0, 1.0
        while True:
            if self.moving.is_set() and not self.silent:
                self.sent += 1
                task, t = self.tasks[-1], time.monotonic() - self.started
                if task == "Never moves":
                    angle = 0.0
                elif task in ("Gets stuck", "Lifts and holds"):
                    angle = min(20.0, angle + step)
                elif task == "Lowers and releases":
                    angle = max(0.0, angle - step)
                elif t < self.move_s or task == "Never settles":
                    angle = angle + step if abs(angle) < 10 else 0.0
                else:
                    angle = 0.0   # back at the start pose, as the demos end
                self.pub.publish(JointState(name=["left_arm_elbow_flex"], position=[radians(angle)]))
            time.sleep(1 / 30)

    def start(self, task):
        self.tasks.append(task)
        self.started = time.monotonic()
        self.silent = self.silent_starts > 0
        self.silent_starts -= self.silent
        self.moving.set()
        return True

    def reset(self):
        self.moving.clear()
        self.pub.publish(JointState(name=["left_arm_elbow_flex"], position=[0.0]))   # reset drives the arms home
        threading.Timer(self.reset_s, self.on_event, ("reset_done", None)).start()
        if self.episodes >= 0:
            threading.Timer(self.save_s, lambda: setattr(self, "episodes", self.episodes + 1)).start()
        return True   # LeRobotSession.reset() returns True once accepted (see test_session_reset_accepted)

    def end(self):
        self.moving.clear()   # hold ending: arms stay where they are
        self.ends += 1
        threading.Timer(self.reset_s, self.on_event, ("segment_ended", None)).start()
        if self.episodes >= 0:
            threading.Timer(self.save_s, lambda: setattr(self, "episodes", self.episodes + 1)).start()
        return True

    def ask(self, question):
        answer = self.answers.pop(0) if self.answers else "Yes, it is."
        threading.Timer(0.2, self.on_event, ("query_answered", answer)).start()
        return "queued"

    def episodes_recorded(self):
        return self.episodes

    def requests(self):
        return self.sent

    def diagnose(self):
        return "fake engine"

    def close(self):
        self.closed = True


class SkillRunnerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.tmp = Path(tempfile.mkdtemp())
        (cls.tmp / "skills.yaml").write_text(SKILLS)
        cls.driver = XLeRobotDriver(parameter_overrides=[
            Parameter("mock_hardware", value=True), Parameter("write_joints_on_arrival", value=True),
            Parameter("state_publish_rate", value=30.0)])
        cls.helper = rclpy.create_node("test_helper")
        cls.fakes = {}

        def make_session(on_event, name="default"):   # one fake per session name, reopened on a switch back
            cls.fakes.setdefault(name, FakeSession(cls.helper, on_event, name)).closed = False
            return cls.fakes[name]

        cls.runner = SkillRunner(
            session_factory=make_session,
            parameter_overrides=[Parameter("skills_file", value=str(cls.tmp / "skills.yaml")),
                                 Parameter("check_docked", value=False),
                                 Parameter("runs_file", value=str(cls.tmp / "runs.csv"))])
        cls.session = cls.runner.session
        cls.executor = MultiThreadedExecutor()
        for node in (cls.driver, cls.helper, cls.runner):
            cls.executor.add_node(node)
        threading.Thread(target=cls.executor.spin, daemon=True).start()
        cls.client = ActionClient(cls.helper, RunSkill, "skills/run_skill")
        assert cls.client.wait_for_server(timeout_sec=5.0)

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.driver.close()
        rclpy.shutdown()

    def run_skill(self, skill, timeout=10.0, record=False):
        done = threading.Event()
        box = {}
        future = self.client.send_goal_async(RunSkill.Goal(skill=skill, record=record))

        def on_goal(f):
            handle = f.result()
            if not handle.accepted:
                box["accepted"] = False
                done.set()
                return
            handle.get_result_async().add_done_callback(lambda r: (box.update(result=r.result().result), done.set()))
        future.add_done_callback(on_goal)
        self.assertTrue(done.wait(timeout), "no result")
        return box.get("result")

    def test_succeeds_after_arms_settle_and_vlm_yes(self):
        r = self.run_skill("place_bucket")
        self.assertEqual(r.outcome, "succeeded")
        self.assertGreater(r.duration_s, 1.0)          # not before the arm stopped moving
        self.assertEqual(self.session.tasks[-1], "Lift bucket")

    def test_vlm_no_keeps_running(self):
        self.session.answers = ["No, it is still on the table."]
        r = self.run_skill("place_bucket")
        self.assertEqual(r.outcome, "succeeded")         # second check said yes
        self.assertTrue(r.detail.lower().startswith("yes"))

    def test_no_done_check(self):
        self.assertEqual(self.run_skill("no_check").outcome, "succeeded")

    def test_docked_check_reads_map_pose_from_tf(self):
        """Docked check takes robot's map position from TF (map -> base_footprint): refuses away from dock."""
        skill, goal = self.runner.skills["place_bucket"], RunSkill.Goal(skill="place_bucket")
        self.runner.set_parameters([Parameter("check_docked", value=True)])
        try:
            self.assertIn("no map pose", self.runner.refusal(goal, skill))
            tf = TransformBroadcaster(self.helper)   # on robot: AMCL + odometry on /tf, sent continuously
            msg = TransformStamped()
            msg.header.frame_id, msg.child_frame_id = "map", "base_footprint"
            msg.transform.rotation.w = 1.0
            sending = threading.Event()
            sending.set()

            def send():   # in the background: runner listens to TF only during its lookup (map_xy)
                while sending.is_set():
                    msg.header.stamp = self.helper.get_clock().now().to_msg()
                    tf.sendTransform(msg)
                    time.sleep(0.05)

            sender = threading.Thread(target=send, daemon=True)
            sender.start()
            for x, expected in ((0.30, "not docked: 30 cm from the dock"), (0.01, "")):
                msg.transform.translation.x = x
                time.sleep(0.2)
                self.assertEqual(self.runner.refusal(goal, skill), expected)
        finally:
            if "sending" in locals():
                sending.clear()
                sender.join(timeout=1.0)
            self.runner.set_parameters([Parameter("check_docked", value=False)])

    def test_episode_numbered_at_start(self):
        """Recorded run gets the episode saved after earlier ones, also when its reset times out before save."""
        try:
            self.session.episodes = 3
            self.assertEqual(self.run_skill("no_check", record=True).episode, 3)           # saved at once
            self.session.reset_s, self.session.save_s = 2.5, 2.2                           # reset_timeout_s 2.0
            r = self.run_skill("no_check", record=True)
            self.assertEqual((r.outcome, r.detail), ("failed", "arms did not report back at rest"))
            self.assertEqual(r.episode, 4)                                                 # not 3 (count before save)
            time.sleep(0.6)   # late reset_done and save land
            self.session.reset_s, self.session.save_s = 0.2, 0.1
            self.assertEqual(self.run_skill("no_check").episode, -1)                       # not recorded
        finally:
            time.sleep(0.6)
            self.session.episodes, self.session.reset_s, self.session.save_s = -1, 0.2, 0.1

    def test_stalled_away_from_rest(self):
        """Holding still away from start pose ends the run as stalled, not succeeded."""
        r = self.run_skill("stuck")
        self.assertEqual(r.outcome, "stalled")
        self.assertLess(r.duration_s, 6.0)

    def test_never_left_rest_is_stalled_not_done(self):
        """Arms still at start pose: not done, stalled once start_s is over."""
        r = self.run_skill("still_start")
        self.assertEqual(r.outcome, "stalled")
        self.assertIn("never left rest", r.detail)
        self.assertGreater(r.duration_s, 1.5)

    def test_glides_home_before_save(self):
        """Run ending away from rest: runner sends its own arm commands home right after reset."""
        glide = []
        sub = self.helper.create_subscription(
            JointState, "joint_commands", lambda m: glide.append(m) if len(m.name) == 10 else None, 50)
        try:
            r = self.run_skill("stuck")
        finally:
            self.helper.destroy_subscription(sub)
        self.assertEqual(r.outcome, "stalled")
        self.assertGreater(len(glide), 3)
        self.assertLess(abs(glide[-1].position[glide[-1].name.index("left_arm_elbow_flex")]), radians(3.0))

    def call(self, service):
        future = self.helper.create_client(Trigger, service).call_async(Trigger.Request())
        while not future.done():
            time.sleep(0.01)
        return future.result()

    def test_hold_ending_keeps_pose_until_return_to_rest(self):
        """Hold skill: done once still away from rest, episode saved, no glide home.

        Other skills refused until skills/return_to_rest glides arms back.
        """
        glide, order = [], []
        sub = self.helper.create_subscription(
            JointState, "joint_commands",
            lambda m: order.append("grippers") if "left_arm_gripper" in m.name
            else (order.append("glide"), glide.append(m)) if len(m.name) == 10 else None, 50)
        self.assertTrue(self.helper.create_client(Trigger, "skills/return_to_rest").wait_for_service(timeout_sec=5.0))
        elbow = STILL_JOINTS.index("left_arm_elbow_flex")
        try:
            self.session.episodes = 5
            r = self.run_skill("lift_tray", record=True)
            self.assertEqual((r.outcome, r.detail, r.episode), ("succeeded", "holding", 5))
            time.sleep(0.5)
            self.assertEqual(glide, [])                                  # no return move
            self.assertGreater(abs(self.runner.still[-1][1][elbow]), 10.0)   # still holding up
            r = self.run_skill("no_check")
            self.assertEqual(r.outcome, "refused")
            self.assertIn("arms holding after lift_tray", r.detail)

            order.clear()
            back = self.call("skills/return_to_rest")
            self.assertEqual((back.success, back.message), (True, "arms back at rest"))
            self.assertGreater(len(glide), 3)
            self.assertIn("grippers", order)                                   # grippers opened (release_open) ...
            self.assertLess(order.index("grippers"), order.index("glide"))     # ... before arms moved
            self.assertLess(abs(glide[-1].position[glide[-1].name.index("left_arm_elbow_flex")]), radians(3.0))
            self.assertIsNone(self.runner.held)
            self.assertEqual(self.run_skill("no_check").outcome, "succeeded")
            self.assertEqual(self.call("skills/return_to_rest").message, "not holding: arms at rest")
        finally:
            self.helper.destroy_subscription(sub)
            self.runner.held = None
            time.sleep(0.3)
            self.session.episodes = -1

    def test_hold_ending_back_at_rest_fails(self):
        """Hold skill whose arms settle back at rest: failed (nothing held), nothing left holding."""
        r = self.run_skill("lift_drops")
        self.assertEqual((r.outcome, r.detail), ("failed", "back at rest: not holding"))
        self.assertIsNone(self.runner.held)

    def test_lower_continues_hold_and_returns_to_rest(self):
        """from_hold skill runs only while its hold skill holds; set down at its start pose: succeeded, hold cleared."""
        try:
            r = self.run_skill("lower_tray")
            self.assertEqual(r.outcome, "refused")
            self.assertIn("lower_tray continues lift_tray's hold: arms aren't holding", r.detail)
            self.assertEqual(self.run_skill("lift_tray").outcome, "succeeded")

            r = self.run_skill("lower_tray")
            self.assertEqual(r.outcome, "succeeded", r.detail)
            self.assertIsNone(self.runner.held)
            elbow = STILL_JOINTS.index("left_arm_elbow_flex")
            self.assertLess(abs(self.runner.still[-1][1][elbow]), 3.0)
            self.assertEqual(self.run_skill("no_check").outcome, "succeeded")   # free again
        finally:
            self.runner.held = None
            time.sleep(0.3)

    def test_lower_that_fails_keeps_holding(self):
        """from_hold skill that doesn't get back to rest: stopped where the arms are, no glide home, still holding."""
        glide = []
        sub = self.helper.create_subscription(
            JointState, "joint_commands", lambda m: glide.append(m) if len(m.name) == 10 else None, 50)
        try:
            self.assertEqual(self.run_skill("lift_tray").outcome, "succeeded")
            r = self.run_skill("lower_stuck")
            self.assertEqual(r.outcome, "stalled")
            time.sleep(0.5)

            self.assertEqual(glide, [])                       # no return move with tray gripped
            self.assertEqual(self.runner.held[0], "lift_tray")
            self.assertEqual(self.run_skill("no_check").outcome, "refused")
            back = self.call("skills/return_to_rest")
            self.assertEqual((back.success, back.message), (True, "arms back at rest"))
        finally:
            self.helper.destroy_subscription(sub)
            self.runner.held = None
            time.sleep(0.3)

    def test_lower_without_policy_requests_restarts_once(self):
        """from_hold run whose policy never asks for actions: segment restarted once from the hold, then sets down."""
        try:
            self.assertEqual(self.run_skill("lift_tray").outcome, "succeeded")
            tasks, ends = len(self.session.tasks), self.session.ends
            self.session.silent_starts = 1
            r = self.run_skill("lower_quick")
            self.assertEqual(r.outcome, "succeeded", r.detail)
            self.assertEqual(self.session.tasks[tasks:], ["Lowers and releases"] * 2)   # started, restarted
            self.assertEqual(self.session.ends, ends + 1)                               # one stop, no return move
            self.assertIsNone(self.runner.held)
        finally:
            self.session.silent_starts = 0
            if self.runner.held is not None:
                self.call("skills/return_to_rest")
            self.runner.held = None
            time.sleep(0.3)

    def test_lower_still_silent_after_restart_keeps_holding(self):
        """No second restart: still no requests -> run ends (timeout) where the arms are, tray still held."""
        try:
            self.assertEqual(self.run_skill("lift_tray").outcome, "succeeded")
            tasks = len(self.session.tasks)
            self.session.silent_starts = 2
            r = self.run_skill("lower_quick")
            self.assertIn(r.outcome, ("stalled", "timeout"), r.detail)   # stall rule or timeout, whichever first
            self.assertEqual(self.session.tasks[tasks:], ["Lowers and releases"] * 2)   # one restart only
            self.assertEqual(self.runner.held[0], "lift_tray")
        finally:
            self.session.silent_starts = 0
            if self.runner.held is not None:   # arms back at rest whatever failed, for the next tests
                back = self.call("skills/return_to_rest")
                self.assertEqual((back.success, back.message), (True, "arms back at rest"))
            self.runner.held = None
            time.sleep(0.3)

    def test_from_hold_must_name_a_hold_skill(self):
        bad = self.tmp / "bad_from_hold.yaml"
        bad.write_text(SKILLS.replace("from_hold: lift_tray}\n    lower_stuck",
                                      "from_hold: no_check}\n    lower_stuck"))
        with self.assertRaisesRegex(ValueError, "lower_tray: no_check"):
            SkillRunner(session_factory=lambda on_event, name="default": None,
                        parameter_overrides=[Parameter("skills_file", value=str(bad))])

    def test_session_end_stops_without_return(self):
        """LeRobotSession.end(): segment stopped and policy paused as in reset(), no return move requested.

        Uses RolloutController internals: names must still be there in the installed LeRobot."""
        import inspect
        from types import SimpleNamespace

        from lerobot.rollout import RolloutController
        from xlerobot_policy.session import LeRobotSession
        names = ("_control_lock", "_stopped", "_stop_requested", "_running", "_start_requested", "_segment_stop",
                 "_wake", "_ctx")
        source = inspect.getsource(RolloutController.__init__)
        self.assertEqual([n for n in names if f"self.{n} =" not in source], [])
        paused = []
        c = SimpleNamespace(**{n: threading.Event() for n in names[1:-1]}, _reset_requested=threading.Event(),
                            _control_lock=threading.Lock(),
                            _ctx=SimpleNamespace(policy=SimpleNamespace(inference=SimpleNamespace(
                                pause=lambda: paused.append(True)))))
        session = LeRobotSession.__new__(LeRobotSession)
        session.controller = c
        self.assertFalse(session.end())                  # no segment running
        c._running.set()
        c._start_requested.set()
        self.assertTrue(session.end())
        self.assertTrue(c._segment_stop.is_set() and c._wake.is_set() and paused)
        self.assertFalse(c._start_requested.is_set() or c._reset_requested.is_set())

    def test_timeout(self):
        r = self.run_skill("slow")
        self.assertEqual(r.outcome, "timeout")

    def test_unknown_skill_refused(self):
        r = self.run_skill("juggle")
        self.assertEqual(r.outcome, "refused")
        self.assertIn("unknown skill", r.detail)

    def test_stop_from_foxglove(self):
        trigger = self.helper.create_client(Trigger, "skills/run_slow")
        stop = self.helper.create_client(Trigger, "skills/stop_skill")
        self.assertTrue(trigger.wait_for_service(timeout_sec=5.0))
        resp = trigger.call_async(Trigger.Request())
        while not resp.done():
            time.sleep(0.01)
        self.assertTrue(resp.result().success)
        time.sleep(0.5)
        stop.call_async(Trigger.Request())
        t0 = time.monotonic()
        while self.runner.phase != "idle" or self.runner.last_outcome == "" and time.monotonic() - t0 < 5:
            time.sleep(0.05)
        self.assertEqual(self.runner.last_outcome, "canceled")

    def test_session_reset_accepted(self):
        """RolloutController.reset() returns False when task text was unchanged.

        LeRobotSession must not report that as failure."""
        from types import SimpleNamespace

        from xlerobot_policy.session import LeRobotSession
        controller = SimpleNamespace(reset=lambda: False, stopped=False, failed=False)
        session = LeRobotSession.__new__(LeRobotSession)
        session.controller = controller
        self.assertTrue(session.reset())
        controller.stopped = True
        self.assertFalse(session.reset())

    def test_trials_label_live(self):
        """skill_trials: success, discard (redone), failure with a note, a stop with x. Verdicts land in runs.csv."""
        from xlerobot_policy.skill_trials import Trials

        keys = iter(["\n", "s", "\n", "d", "\n", "f"])
        lines = iter(["", "layout wrong", "no grasp"])
        trials = Trials(self.helper, "no_check", 2, key=lambda timeout: None if timeout == 0.0 else next(keys),
                        line=lambda prompt: next(lines), out=lambda text: None)
        self.assertEqual(trials.run(), {"succeeded": 1, "failed": 1, "discarded": 1, "skipped": 0})

        with open(self.tmp / "runs.csv") as f:
            rows = list(csv.DictReader(f))[-3:]
        self.assertEqual([(r["outcome"], r["outcome_source"]) for r in rows],
                         [("succeeded", "human"), ("discarded", "human"), ("failed", "human")])
        self.assertTrue(rows[1]["detail"].startswith("layout wrong | runner: succeeded"))
        self.assertTrue(rows[2]["detail"].startswith("no grasp | runner: succeeded"))

    def test_trials_skip_keeps_auto(self):
        """Enter at the verdict prompt: run counts, no label call, runner's auto label stays."""
        from xlerobot_policy.skill_trials import Trials

        keys = iter(["\n", "\n"])
        trials = Trials(self.helper, "no_check", 1, key=lambda timeout: None if timeout == 0.0 else next(keys),
                        line=lambda prompt: self.fail("no note prompt when skipped"), out=lambda text: None)
        self.assertEqual(trials.run()["skipped"], 1)

        with open(self.tmp / "runs.csv") as f:
            last = list(csv.DictReader(f))[-1]
        self.assertEqual((last["outcome"], last["outcome_source"]), ("succeeded", "auto"))

    def test_trials_stop_with_x(self):
        from xlerobot_policy.skill_trials import Trials

        keys = iter(["\n", "f"])
        during = iter([None, None, "x"])
        trials = Trials(self.helper, "slow", 1,
                        key=lambda timeout: next(during, None) if timeout == 0.0 else next(keys),
                        line=lambda prompt: "", out=lambda text: None)
        self.assertEqual(trials.run()["failed"], 1)

        with open(self.tmp / "runs.csv") as f:
            last = list(csv.DictReader(f))[-1]
        self.assertEqual((last["outcome"], last["outcome_source"]), ("failed", "human"))
        self.assertIn("runner: canceled", last["detail"])

    def test_plan_pairs_alternate(self):
        """Plan pairs: warm-up per skill, then every layout once per skill, first skill alternating per layout."""
        from xlerobot_policy.skill_trials import expand_plan

        plan = expand_plan({"layouts": {"L1": "a", "L2": "b", "L3": "c"},
                            "pairs": {"skills": ["A", "B"], "layouts": ["L1", "L2", "L3"], "warmup": "L1"}})
        self.assertEqual([(t["skill"], t["layout"], t["kind"]) for t in plan["trials"]],
                         [("A", "L1", "warmup"), ("B", "L1", "warmup"), ("A", "L1", "score"), ("B", "L1", "score"),
                          ("B", "L2", "score"), ("A", "L2", "score"), ("A", "L3", "score"), ("B", "L3", "score")])
        with self.assertRaisesRegex(ValueError, "not in layouts"):
            expand_plan({"layouts": {"L1": "a"}, "trials": [{"skill": "A", "layout": "L9"}]})
        with self.assertRaisesRegex(ValueError, "no trials"):
            expand_plan({"layouts": {"L1": "a"}})

    def test_trials_plan_blind(self):
        """Plan mode: blind prompts, warm-ups labelled discarded, discard redone, tags, and notes in scores file."""
        from xlerobot_policy.skill_trials import expand_plan, PlanTrials

        plan = expand_plan({"name": "ab", "blind": True, "layouts": {"L1": "spoon left", "L2": "spoon right"},
                            "pairs": {"skills": ["no_check", "place_bucket"], "layouts": ["L1", "L2"],
                                      "warmup": "L1"}})
        keys = iter(["\n", "\n",               # two warm-ups: start only
                     "\n", "s", "\n", "d",     # trial 3 succeeds; trial 4 discarded ...
                     "\n", "f",               # ... and redone: fails
                     "\n", "f", "\n", "s"])    # trials 5, 6
        lines = iter(["", "",                  # trial 3: no tags, no note
                      "layout wrong",          # trial 4 discard: note only
                      "off_target", "",        # trial 4 redo
                      "no_grasp wrong_arm", "slow start", "", ""])
        shown = []
        scores, cmd_dir = self.tmp / "trials_ab.csv", self.tmp / "cmd"
        trials = PlanTrials(self.helper, plan, scores, log_dir=cmd_dir,
                            key=lambda timeout: None if timeout == 0.0 else next(keys),
                            line=lambda prompt: next(lines), out=shown.append)
        counts = trials.run()
        self.assertEqual(counts[("no_check", "succeeded")] + counts[("place_bucket", "succeeded")], 2)
        self.assertEqual(counts[("place_bucket", "discarded")] + counts[("no_check", "discarded")], 1)

        before_summary = "\n".join(shown[:next(i for i, x in enumerate(shown) if x.startswith("\nResults"))])
        self.assertNotIn("no_check", before_summary)          # blind
        self.assertNotIn("place_bucket", before_summary)
        self.assertIn("layout L2: spoon right", before_summary)

        with open(scores) as f:
            rows = list(csv.DictReader(f))
        self.assertEqual([(r["trial"], r["kind"], r["verdict"]) for r in rows],
                         [("1", "warmup", "discarded"), ("2", "warmup", "discarded"), ("3", "score", "succeeded"),
                          ("4", "score", "discarded"), ("4", "score", "failed"), ("5", "score", "failed"),
                          ("6", "score", "succeeded")])
        self.assertEqual((rows[4]["tags"], rows[5]["tags"], rows[5]["note"]),
                         ("off_target", "no_grasp wrong_arm", "slow start"))
        self.assertTrue(all(Path(r["commands_file"]).stat().st_size > 0 for r in rows))
        self.assertTrue(rows[4]["commands_file"].endswith("ab_04_redo1_cmd.txt"))

        with open(self.tmp / "runs.csv") as f:
            last = list(csv.DictReader(f))[-7:]
        self.assertEqual((last[0]["outcome"], last[0]["outcome_source"]), ("discarded", "human"))   # warm-up
        self.assertTrue(last[0]["detail"].startswith("warm-up"))
        self.assertTrue(last[5]["detail"].startswith("tags: no_grasp wrong_arm; slow start"))

    def test_label_rejects_unknown_outcome(self):
        from xlerobot_interfaces.srv import LabelRun

        client = self.helper.create_client(LabelRun, "skills/label_run")
        self.assertTrue(client.wait_for_service(timeout_sec=5.0))
        future = client.call_async(LabelRun.Request(outcome="maybe"))
        while not future.done():
            time.sleep(0.01)
        self.assertFalse(future.result().success)

    def test_switches_policy_session_per_skill(self):
        r = self.run_skill("tidy_eraser")
        self.assertEqual((r.outcome, self.runner.session_name), ("succeeded", "tidy"))
        self.assertTrue(self.fakes["default"].closed)
        self.assertEqual(self.fakes["tidy"].tasks[-1], "Put the eraser in the cup")

        r = self.run_skill("no_check")                  # back to default session's policy
        self.assertEqual((r.outcome, self.runner.session_name), ("succeeded", "default"))
        self.assertTrue(self.fakes["tidy"].closed)
        self.assertFalse(self.fakes["default"].closed)

    def test_unknown_session_rejected(self):
        bad = self.tmp / "bad_skills.yaml"
        bad.write_text(SKILLS.replace("session: tidy}", "session: nope}"))
        with self.assertRaisesRegex(ValueError, "nope"):
            SkillRunner(session_factory=lambda on_event, name="default": None,     # raises before any service
                        parameter_overrides=[Parameter("skills_file", value=str(bad))])

    def test_unknown_ending_rejected(self):
        bad = self.tmp / "bad_ending.yaml"
        bad.write_text(SKILLS.replace("ending: hold, hold_s", "ending: carry, hold_s"))
        with self.assertRaisesRegex(ValueError, "lift_tray: carry"):
            SkillRunner(session_factory=lambda on_event, name="default": None,
                        parameter_overrides=[Parameter("skills_file", value=str(bad))])

    def test_zz_runs_logged(self):   # runs last (unittest sorts by name)
        with open(self.tmp / "runs.csv") as f:
            rows = list(csv.DictReader(f))
        self.assertGreaterEqual(len(rows), 5)
        self.assertEqual(set(rows[0]), {"time", "skill", "task", "outcome", "outcome_source", "duration_s", "episode",
                                        "detail"})
        self.assertLessEqual({r["outcome_source"] for r in rows}, {"auto", "human"})   # human: labelled by trial tests


if __name__ == "__main__":
    unittest.main()
