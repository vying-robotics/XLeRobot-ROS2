# xlerobot_policy

Skill runner: learned skills (LeRobot policies) as a ROS 2 action, start to rest, every run logged. 

Design: `docs/skill_runner.md` (ROS driver owns servo buses, the policy's joint I/O goes through it)

| File | Role |
| --- | --- |
| `xlerobot_policy/skill_runner.py` | Node: `/skills/run_skill` (RunSkill action), `/skills/run_<name>` and `/skills/stop_skill` (Trigger, for Foxglove), `/skills/run_status`. done = arms still, then the skill's VLM question. Timeout and cancel reset the arms. One `runs.csv` row per run (`outcome_source` auto, set to human after a video check) |
| `xlerobot_policy/session.py` | One policy kept warm: LeRobot's `RolloutController` built from `lerobot-rollout` flags (same as `training/rollout_real.sh`) |
| `xlerobot_policy/xlerobot_ros.py` | LeRobot robot `xlerobot_ros`: arm joints via driver's `/joint_states` and `/joint_commands`, cameras read directly. Features match `xlerobot_2wheels` (datasets merge) |
| `config/skills.yaml` | Session flags (policy, cameras, recording) and skills (task text, timeout, done question) |

Run (Jetson, driver with `write_joints_on_arrival:=true` and `state_publish_rate:=30.0`):

```bash
ros2 run xlerobot_policy skill_runner --ros-args -p skills_file:=$(ros2 pkg prefix xlerobot_policy)/share/xlerobot_policy/config/skills.yaml
ros2 action send_goal /skills/run_skill xlerobot_interfaces/action/RunSkill "{skill: place_bucket, record: true}" --feedback
```

Tests (rclpy and LeRobot in one Python, as on Jetson; on workstation in the `xlerobot-bimanual:jazzy-dev` image): `test/test_xlerobot_ros.py` (robot class against mock driver), `test/test_skill_runner.py` (run cycle with a fake policy session)
