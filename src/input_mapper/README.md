# input_mapper

Maps a gamepad (`/joy` from the `joy` package) to the two inputs `exo_controller` reads:

- `/intent` (`exo_msgs/Intent`): enable, mode, blend ratio, e-stop
- `/teleop_cmd` (`sensor_msgs/JointState`, `velocity` field): joint velocity commands for TELEOP

Both are published on a timer (`publish_rate`, 50 Hz) rather than once per `/joy` message, because the controller zeros torque when `/intent` or `/teleop_cmd` stops arriving. If `/joy` is silent for `joy_timeout` (gamepad unplugged, `joy_node` died), enable is turned off.

Start it with the rest of the stack: `ros2 launch bringup_robot bringup.launch.py teleop:=true`.

## Controls

The defaults use the SDL GameController layout that the Jazzy `joy` node reports. Shown here for a PS4/PS5 pad:

| Input | Default index | Action |
|---|---|---|
| Options / Start | button 6 | toggle enable |
| Circle | button 1 | e-stop: sends `estop=true` for at least `estop_hold` (0.5 s) and turns enable off. The controller latches it; release Circle, then press Start to enable again. |
| Triangle | button 3 | cycle mode IDLE → TELEOP → POLICY |
| Left stick Y | axis 1 | left hip velocity (left knee while L1 is held) |
| Right stick Y | axis 3 | right hip velocity (right knee while R1 is held) |
| L1 / R1 | buttons 9 / 10 | hold to move that stick from hip to knee |

Stick values within `deadzone` (0.1) of center read as zero. Full deflection gives `max_velocity` (0.5 rad/s). A button or axis index that the gamepad doesn't report reads as released or centered, and a warning is logged once.

`blend_ratio` (default `0.0`) is a parameter rather than a button, so POLICY produces no torque until you raise it on purpose:

```bash
ros2 param set /input_mapper blend_ratio 0.3
```

## Parameters

`joints` (in this order: left hip, left knee, right hip, right knee), `axis_left_y`, `axis_right_y`, `button_left_knee`, `button_right_knee`, `button_enable`, `button_estop`, `button_mode`, `deadzone`, `max_velocity`, `blend_ratio`, `publish_rate`, `joy_timeout` and `estop_hold`.

The button and axis numbers are untested on a physical gamepad. Check them with `ros2 topic echo /joy` and override them in a parameter file if they differ.
