# Skill Runner Design

Start a learned skill programmatically, run until done or timeout, stop, return arms to rest, and record every run for the data flywheel. The planner, Foxglove UI, and task sequencer all call skills through this one runner

Implemented in `xlerobot_policy` (`skill_runner.py`). The planner is the client

## Components

| Piece | How it runs | Limits for a butler |
| --- | --- | --- |
| Policy trials (`training/rollout_real.sh`) | `lerobot-rollout --strategy.type=episodic`, keys n / r / q in an ssh terminal; local, RTC or served (Zenoh to 5090) inference | Keyboard-driven; reconnects the robot and asks calibration question on every start |
| Navigation skills (`xlerobot_navigation/scripts/nav_skills.py`) | Trigger services `/skills/dock`, `/undock`, `/stop`, `/go_to_<place>`, status on `/skills/status` | Base only |
| ROS driver (`xlerobot_driver/driver_node.py`) | LeRobot `xlerobot_2wheels` plugin, opens both servo buses (`port1`, `port2`: arms, head, wheels); `cmd_vel` via twist_mux, `joint_commands` (JointState), `joint_states` at 15 Hz, `enable` (SetBool), arm targets bounded to 15° per step | Can't release the buses |

Arms and wheels share the two Feetech buses and only one process can open a serial port, so today either the ROS driver (navigation) or `lerobot-rollout` (policy) runs, never both.

## Build

| Piece | State |
| --- | --- |
| `xlerobot_interfaces` (RunSkill.action, SkillRun.msg) | Built (Lyrical and Jazzy) |
| Driver: `write_joints_on_arrival` parameter (default off), joint states stamped at bus read | Done, tests on mock hardware (`test/test_driver_node.py`) |
| `xlerobot_ros` robot class | Done against the mock driver: features match `xlerobot_2wheels`, command → joint state 25 ms at 30 Hz, 15° step bound applies |
| Skill runner node + `skills.yaml` | Run cycle tested with a fake session (success, VLM "no" then "yes", timeout, refusal, Foxglove stop, runs.csv) |
| `LeRobotSession` (RolloutController) | Butler SmolVLA on Orin, 3 cameras, sentry recording (H.264 live), 31 recorded runs in 6 sessions |

## LeRobot support

LeRobot 0.7.0 (Jetson; 0.7.1 workstation) ships `lerobot.rollout.RolloutController` (`docs/source/inference.mdx`, "Programmatic control"): thread-safe `start()`, `set_task(text)`, `reset()`, `stop()` with robot and policy kept warm, `RolloutEvent` callbacks, and `ask(question)` to an OpenAI-compatible VLM (Qwen3-VL / Cosmos-Reason2) for `check_done()`.

A run segment ends with a hold; `reset()` drives arms back to the pose captured at connect. Only the `base` and `sentry` strategies are restartable; `sentry` records.

Runner is a ROS 2 node embedding a `RolloutController`; rclpy and LeRobot share one Python on Jetson.

## More than one policy

A skills file can name more sessions under `sessions:` (same keys as `session:`), and a skill with `session: <name>` runs on that policy; the rest use `session:`. Only one session is open at a time, because it owns the USB cameras: when a skill needs another policy, the runner closes the open session (its recording is finalized) and starts the other one, then stays on it.

Status says `switching policy: <a> -> <b>`, RunSkill feedback phase is `switching`, and the skill's timeout starts once new policy is up. A switch costs about a policy load plus camera connect (runner start-up is 17-32 s on Orin). If new session doesn't start, the previous one is reopened and the run fails with error. Each session records its own flywheel dataset; a switch back starts a new one.

LeRobot keeps one policy per rollout context and caches its inference engine at setup (control loop and controller),
so swapping policies inside one session isn't supported.

## Bus ownership

LeRobot talks to hardware through a `Robot` class (`connect`, `get_observation`, `send_action`, `disconnect`). The `xlerobot_2wheels` plugin implements it on the serial buses.

### Ownership: policy I/O over ROS

A second LeRobot robot class, `xlerobot_ros` (in `xlerobot_policy`), does the policy's I/O through the `xlerobot_driver`:

| `Robot` method | `xlerobot_ros` |
| --- | --- |
| `get_observation()` | Latest `/joint_states` (12 arm joints, degrees as the plugin reports them) + `/base_velocity`, plus the 3 USB cameras through LeRobot's own `OpenCVCamera` with same settings as `rollout_real.sh` |
| `send_action()` | Arm targets → `/joint_commands` (JointState); base velocities dropped (skills run docked; base stays under twist_mux) |
| `hold()` (command hold, used by RTC) | Republish current positions as the target |
| `connect()` / `calibrate()` | Wait for `/joint_states`; no calibration (driver owns it) |
| Features, `robot_type` | Identical to `xlerobot_2wheels`, so recorded episodes merge with all existing datasets |

Cameras stay in the runner (same OpenCV capture, size, fps), so image path the policies were trained on doesn't change. Only joint path gains a ROS hop. Runner republishes the head image (compressed, ~5 Hz) for Foxglove and `look()`

Driver changes: arm commands written to bus as each one arrives (not on driver's own timer), `joint_states` published right after each read at 30 Hz (from 15) and stamped on read. Existing 15 degree step bound equals `rollout_real.sh`'s `MAX_STEP=15`. Two free-running 30 Hz clocks would add up to 33 ms (17 ms on average) and, worse, beat against each other (an occasional skipped or doubled command: velocity jumps); writing on arrival keeps added latency at about the ROS hop (~1–2 ms on Jetson)

Delays: inference 85 ms (ACT, Orin) to ~780 ms (SmolVLA, 20.7 Hz loop), served round trips 70–235 ms, chunks played open loop for 10–100 steps; arm motion per frame median 0.4–1.1°.

Advantages:

- **One ROS stack for robot and twin**: twin's bridge (`xlerobot_hardware/scripts/twin_bridge.py`)
  already maps `joint_commands` and `cmd_vel` onto MuJoCo twin, so the same runner, skills, and planner run in twin by a launch argument. In sim, `xlerobot_ros` takes its camera images from twin's ROS image topics instead
  of OpenCV (new: twin's cameras published as ROS topics)
- Every arm command (policy, leader arms, Foxglove, planner) passes driver's limits and 15° step bound
- Nav2, wheel odometry, joint states, and safety stop never pause. One place stops everything (driver `enable`)
- Arm and base can move together later for whole-body tasks. rosbag / Foxglove see the whole skill
- Stock XLeRobot hardware: runner works on any XLeRobot

Cost and risk: a small extra joint latency and any timing jitter against direct bus path the policies were trained and scored on. **Gate:** SmolVLA real + sim, 10 bucket trials through `xlerobot_ros` vs its 14/20 in E1, plus velocity jumps per minute (`e1_execution_table.py`; 150 in E1) and the round trip from command to joint state.

Demo recording with leader arms (`record_real.sh`) still opens buses directly; it runs with the driver stopped, as now.

## Data Flywheel: recording every run

Runner uses `sentry` strategy with `--interactive` semantics: restartable, and each run segment saves as its own episode. Sentry forces streaming encoding (video encoded inside control loop); runner turns it back off (session option `encode_after_run`, default true): frames are written as images by background threads during run and the video is encoded when the run's episode is saved, after arms are back at rest, as `rollout_real.sh` records.

Streaming encoding of 3 cameras had held the loop at ~19 Hz (down to 10) on Orin and starved local RTC. Frames carry task text actually sent to policy. Per policy session one dataset, e.g. `local/flywheel_smolvla_butler_v1_<date>`

Runner adds a sidecar `runs.csv` per dataset, one row per run (refusals, timeouts and cancels included): time, skill, task text, outcome (succeeded / timeout / canceled / refused / failed), `outcome_source` (`auto`: stillness + VLM check; `human`: set after a video check), duration, episode index, detail (VLM answer, refusal reason or error). It stays the source of truth

Outcome labels in the dataset itself use LeRobot's standard per-frame features (`lerobot/utils/constants.py`; `lerobot-eval` and RL tools write them): `next.success`, `next.done` (1 on last frame), `next.reward` (sparse: 1 on last frame of a success). Outcome is only known after run's last frames are saved, so a harvest step writes them from `runs.csv` with `lerobot.datasets.dataset_tools.add_features` before training or pushing. Not in the episode metadata: LeRobot v3 keeps it internal (file indices, frame ranges, stats)

The flywheel harvest (filtered behaviour cloning) keeps episodes ending in success, after a quick video check for `auto` outcomes

Tools:
- `skill_trials` (trial loop, s / f / d verdict keys, Enter skips. Note as position, orientation, arm, misc)
  - plan mode (`--plan trials.yaml`, example `config/trials.example.yaml`):
    layouts shown per trial, several skills,
    blind A/B (pairs generated with alternating order, warm-ups labelled discarded),
    verdict + behaviour tags + note, a discard reruns the trial, scores CSV per plan, `--from` resumes, `--log-commands` keeps each run's `/joint_commands`
- `training/review_runs.py` (bulk review in FiftyOne; notes become side / orientation / arm fields and failure-mode tags)
- `training/harvest_runs.py` (labels in, verified successes kept, merged)

## Interfaces: `xlerobot_interfaces`

ROS 2 actions are for long-running work with feedback and cancel. Python packages can't generate interfaces, so a small ament_cmake package holds them:

```
xlerobot_interfaces/
  package.xml          # buildtool ament_cmake, rosidl_default_generators; member_of_group rosidl_interface_packages
  CMakeLists.txt       # rosidl_generate_interfaces(${PROJECT_NAME} "action/RunSkill.action" "msg/SkillRun.msg")
  action/RunSkill.action
  msg/SkillRun.msg
```

```
# action/RunSkill.action: one learned skill, start to rest
string skill            # key in the skills file (skills_file parameter: place_bucket, pick_tool, ...)
string task             # optional: another trained instruction ("Put purple pen in the cup"), empty = skill's own
float32 timeout_s       # 0 = skill default
bool record             # false skips the flywheel dataset (dry runs)
---
string outcome          # succeeded | stalled | timeout | canceled | refused | failed
string detail           # refusal reason, VLM's last answer, error
float32 duration_s
int32 episode           # flywheel episode index, -1 if not recorded
---
string phase            # checking | running | confirming | resetting
float32 elapsed_s
string last_answer      # latest VLM check
```

```
# msg/SkillRun.msg: latched status for UI and logs (/skills/run_status)
string skill
string phase
string outcome
float32 elapsed_s
builtin_interfaces/Time stamp
```

### Server behaviour (`xlerobot_policy/skill_runner`)

Defaults below; each skill can override them in the skills file.

**Accepting a goal**

- **One goal at a time:** a goal sent while a skill runs is rejected (not accepted); Foxglove's trigger answers "busy: <skill> running". Planner sequences, runner doesn't queue
- **Refused before any motion** (`refused`, reason in detail):
  - unknown skill
  - policy session failed (restart the runner)
  - arms still holding after a hold skill (see Hold ending)
  - not docked, or no map pose, when skill requires docking (`require_docked`; off with `check_docked:=false`)
  - deferred until after demo: task outside policy's training tasks, safety pause, driver disabled (agent sends only the profile's tasks; a disabled driver ends as `stalled`)
- **Policy switch:** a skill on another session closes the open one first (~15-30 s, phase `switching`); `failed` if the new one doesn't start (previous one reopens)

**How a run ends**

- **Done** → `succeeded`:
  1. Arms first move more than 15° from the run's start (rest) pose (`moved_deg`)
  2. Then every arm joint is back within 5° of rest (`rest_deg`) and moves < 3° (`still_deg`) over 2 s (`still_window_s`), no earlier than 5 s into run (`min_run_s`)
  3. The skill's VLM question (`done_check`), when set, must answer yes; a no keeps run going. SmolVLA can't answer questions, so with it the check is skipped ("done check unavailable")
  - Not needed: a periodic VLM check while robot keeps acting (agent's camera check after the run decides)
- **Stalled** → `stalled`, either:
  - arms move < 3° for 8 s (`stall_s`) while more than 5° from rest (hovering after a missed grasp), or
  - arms never get 15° from rest within 15 s (`start_s`; detail "arms never left rest"). Without this rule, a policy slow to start counted as done at 5 s
- **Timeout** → `timeout`: after the skill's `timeout_s` (default 60 s)
- **Cancel** → `canceled`: planner cancels the goal, or `/skills/stop_skill` (Foxglove, people_guard)
- **Failed** → `failed`: policy session error (no reset: nothing can command the arms), session refused task, or arms not back at rest within 20 s of reset (`reset_timeout_s`)

**Arms back to rest** (every ending except a session error; hold skills: see Hold ending)

- `reset()` pauses policy at once. LeRobot then saves episode (~20-40 s with video encoding) and only after that, makes its own return move.
- So when an arm ends more than 5° from rest (timeout, stall, cancel), runner first glides the arm joints to run's start pose over 3 s (`glide_s`, on `joint_commands`): arms don't hang over the table during save
- Grippers keep their position during glide; LeRobot's return move then only has the grippers left

**Hold ending** (skill option `ending: hold`, default `rest`; for lifting tray to carry it)

- **Done** → `succeeded` (detail "holding"): arms move more than 15° from rest, then every arm joint stays more than 5° from rest and moves < 3° over 3 s (`hold_s`), no earlier than 5 s in; the skill's VLM question applies as above
- **Back at rest instead** → `failed` ("back at rest: not holding"): arms settled within 5° of rest (normal Done rule)
- **No hover stall:** holding still away from rest is the goal. Never leaving rest within 15 s still ends as `stalled`
- **Every ending stops in place** (done, failed, stalled, timeout, cancel, people_guard's stop; not a session error):
  - `LeRobotSession.end()` stops segment without LeRobot's return move; episode is saved (`segment_ended` event)
  - no glide home; driver keeps the arms at their last targets
- **While the arms hold** more than 5° from rest, every skill is refused ("arms holding after <skill>")
- **`/skills/return_to_rest`** (Trigger), once person has taken the item:
  1. The runner glides arm joints to the run's start pose over `glide_s`; grippers keep their position
  2. Then `reset()`: LeRobot's return to the pose captured when the session started, grippers included (an item still gripped is dropped)
  - Replies "arms back at rest", or "arms did not report back at rest" (reset timed out; still counted as holding); "not holding: arms at rest" when nothing is held; "busy" while a skill runs
- **Hold state lives in the runner:** restarting runner while the arms hold loses it, and the new session takes the held pose as its start. Call `/skills/return_to_rest` before stopping the runner

**Status and Foxglove**

- **Phases** (action feedback and `/skills/run_status`): `switching` (policy session change), `running`, `confirming` (VLM question), `resetting` (arms back to rest), `stopping` (hold ending), `idle`. The `.action` comment's `checking` isn't used
- **Foxglove** can't call actions (see `nav_skills.py`): `/skills/run_<skill>` Trigger services send the goal internally; results also go to `/skills/status`, like navigation's

**Observations on the thresholds**

- For most bimanual bucket placements, the rest rule fires before stillness rule
- Tidy failures never return to rest and don't hover either: policy keeps searching (6-50° per 8 s), so stalled rarely fires and the 55 s timeout ends them

Client side (the planner, planned):

- Tools `place_bucket(tray)`, `pick_tool(name)`, `hand_over(name)`, `take_from_person()` send RunSkill goals
- `navigate_to` / `dock` calls nav services
- `look()` takes runner's head image
- `check_done()` the runner's `ask()`
- `say()` the speaker
- Each returns a short result string for the planner

## Safety hooks

- **Stops:** `/skills/stop_skill`, Foxglove and planner's stop all cancel the run: `reset()` → arms to rest (hold skills: stop in place)
- **Driver:** `enable` false freezes arms whatever the runner does
- **Safety layer 2** (person or animal near arms; `xlerobot_navigation/scripts/people_guard.py`): within stop distance in front or at the sides, it calls `/skills/stop_skill` once, and runner ends the run and glides arms home (hold skills: stop in place and keep holding)
  - Deferred until after demo: a hold-in-place pause that resumes with `start()` once clear
