# xlerobot_policy

Skill runner: learned skills (LeRobot policies) as a ROS 2 action, start to rest, every run logged. 

Design: `docs/skill_runner.md` (ROS driver owns servo buses, the policy's joint I/O goes through it)

| File | Role |
| --- | --- |
| `xlerobot_policy/skill_runner.py` | Node: `/skills/run_skill` (RunSkill action), `/skills/run_<name>` and `/skills/stop_skill` (Trigger, for Foxglove), `/skills/label_run` (human verdict), `/skills/run_status`. done = arms back near start pose and still (then the skill's VLM question), stalled = still for 8 s away from rest (missed grasp). Timeout and cancel reset the arms. One `runs.csv` row per run (`outcome_source` auto, set to human after video check) |
| `xlerobot_policy/skill_trials.py` | Trial loop in a terminal (like lerobot-record's keys): **Enter** starts a trial, `x` stops it, then `s` / `f` / `d` (success, failure, discard and redo) plus an optional note label the run through `/skills/label_run` (`outcome_source` human), or **Enter** skips (auto label stays, for bulk review). Tally at the end |
| `xlerobot_policy/session.py` | One policy kept warm: LeRobot's `RolloutController` built from `lerobot-rollout` flags (same as `training/rollout_real.sh`) |
| `xlerobot_policy/xlerobot_ros.py` | LeRobot robot `xlerobot_ros`: arm joints via driver's `/joint_states` and `/joint_commands`, cameras read directly. Features match `xlerobot_2wheels` (datasets merge) |
| `config/skills.example.yaml` | Example skills file: session flags (policy, cameras, recording) and skills (task text, timeout, done question); a project keeps its own |

Run (Jetson, driver with `write_joints_on_arrival:=true` and `state_publish_rate:=30.0`):

```bash
ros2 run xlerobot_policy skill_runner --ros-args -p skills_file:=<your skills.yaml>   # e.g. butler_bringup/config/skills.yaml
ros2 action send_goal /skills/run_skill xlerobot_interfaces/action/RunSkill "{skill: place_bucket, record: true}" --feedback
ros2 run xlerobot_policy skill_trials place_bucket --trials 10   # or: trials with live labels, in its own terminal
```

Tests (rclpy and LeRobot in one Python, as on Jetson; on workstation in the `xlerobot-bimanual:jazzy-dev` image): `test/test_xlerobot_ros.py` (robot class against mock driver), `test/test_skill_runner.py` (run cycle with a fake policy session, reset acceptance, live labelling with scripted keys)
