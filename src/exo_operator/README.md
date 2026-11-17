# exo_operator

A keyboard console for running the exo from the operator's laptop. It sends `exo_msgs/Intent` on `/intent` at 50 Hz and shows what `exo_controller` is doing.

```bash
ros2 run exo_operator operator     # in its own terminal (it reads keys from it)
```

| Key | Action |
|---|---|
| `e` | enable / disable torque |
| `space` | **e-stop**: disables, and stays engaged until released |
| `r` | release the e-stop (torque stays off until you press `e`) |
| `0` / `1` / `2` | mode IDLE / TELEOP / POLICY |
| `+` / `-` | blend ratio ±0.1 (0..1, starts at 0) |
| `q` | quit (sends disable first) |

The status line shows what you're asking for, then what the controller reports: its gate (ACTIVE, DISABLED, FAULT and so on) and the commanded effort per joint.

How it fits with `exo_controller`'s safety rules:
- **Arming:** the controller only accepts an enable it saw go off → on. The console starts disabled and ignores `e` until the controller reports it's receiving `/intent`, so the first `e` that's accepted both arms and enables. If the controller still shows `NOT_ARMED` (for example after a network dropout), press `e` twice.
- **The link is watched:** if the console quits, crashes or loses the network, `/intent` stops, and the controller zeros torque within `intent_timeout` (0.25 s) and disarms.
- **After an e-stop:** `r` then `e`. The controller's e-stop latch clears when it sees `estop=false` with `enable=false`.
- **Blend starts at 0**, so POLICY does nothing until you raise it.

## The physical e-stop

This console is the software side only. The e-stop button on the exo must **cut motor power in hardware**, so it works even if every computer has crashed. The real hardware interface (later) should also read that button and latch the controller's e-stop, so the software knows it happened.

## Without the console

For scripted tests, publish `/intent` continuously yourself:

```bash
ros2 topic pub -r 50 /intent exo_msgs/msg/Intent "{enable: false, mode: 2}"   # arm (Ctrl-C after a moment)
ros2 topic pub -r 50 /intent exo_msgs/msg/Intent "{enable: true, mode: 2, blend_ratio: 0.3}"
```
