# xlerobot_interfaces

Actions and messages for XLeRobot skills (design: `docs/skill_runner.md`)

| Interface | Use |
| --- | --- |
| `action/RunSkill.action` | One learned skill, start to rest: **goal** (skill, optional task text, timeout, record), **result** (outcome, detail, duration, flywheel episode), **feedback** (phase, elapsed, VLM answer). Served by `xlerobot_policy`'s skill runner, called by `xlerobot_tasks` and planner |
| `msg/SkillRun.msg` | Skill runner status, latched on `/skills/run_status` |

Build: `colcon build --packages-select xlerobot_interfaces`

Check: `ros2 interface show xlerobot_interfaces/action/RunSkill`
