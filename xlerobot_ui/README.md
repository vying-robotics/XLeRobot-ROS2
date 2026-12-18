# xlerobot_ui

Operator UI for command, control, and perception: Foxglove with the bridge on the robot

| File | Purpose |
| --- | --- |
| `launch/ui.launch.py` | Foxglove bridge (`ws://<robot>:8765`) + navigation skills node (`xlerobot_navigation`) |
| `config/foxglove_recording_layout.json` | Layout for recording demos (`training/record_real.sh --display_mode=foxglove`, port 8766): head camera on top, both wrist cameras below |
| `config/foxglove_trials_layout.json` | Same view for skill-runner trials (bridge, port 8765): runner republishes its cameras on `/cams/<name>/image/compressed` (~5 Hz) |
| `config/foxglove_layout.json` | Foxglove layout (panels below), 3D map shows cart footprint (red) and heading arrow (green, `/ui/heading`, published by launch) |
| `config/foxglove_light_layout.json` | Foxglove layout without front, rear, and wrist image panels: only head camera. Image streams share Wi-Fi with the served policies' camera frames, better for use while robot drives or runs skills |

## Use

1. On robot with localization, pathplanner, and docking running: `ros2 launch xlerobot_ui ui.launch.py`
2. Foxglove (desktop app or app.foxglove.dev): Foxglove WebSocket → `ws://xlerobot.local:8765`
3. Layout → Import from file → `config/foxglove_layout.json`:
   - 3D map (lidar, plan, robot model, click to publish `/goal_pose`, pose estimate → `/initialpose`) 
   - front ZED image
   - `/skills/status`
   - teleop arrows on `/cmd_vel_ui` (0.1 m/s, 0.4 rad/s, twist_mux overrides Nav2 while held)
   - Buttons for Stop, Dock, Undock, and places

Buttons call the navigation skills (`xlerobot_navigation`), results appear on `/skills/status`.

