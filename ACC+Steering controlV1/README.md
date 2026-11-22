# ACC+Steering controlV1 — one laptop controller for manual STEER + ACC (2026-11-22)

`manual_control.py` drives **both** manual steering and manual longitudinal (ACC) from a single
pygame dashboard — keyboard by default, `--joystick` for gamepad(s), `--detect` to find axes. It is
the laptop UI; the CAN encoding, gating, dead-man and Panda safety all stay on the device.

## Depends on (deploy these first)
- **`Radar disconnected -Engageable`** — the synth-ACC pipeline (carstate/carcontroller + byd.h
  firmware). Engage (ICC button) provides `lat_active`; nothing here reaches the car otherwise.
- **`ManualACC20`** — the ACC injection hook (`acc_inject_hook.py` + templates) in the carcontroller.
- The manual-steer hook (`manual_steer_hook.py`) in the carcontroller (already on the car).

Both device writers must be running (they land values in `/tmp` for the hooks):
`manual_steer_writer.py` (UDP 5557) and `acc_writer.py` (TCP 5558) — both included here under
`device-side/` for convenience.

## Files
```
laptop-side/
  manual_control.py       combined controller (keyboard / --joystick / --detect) + pygame dashboard
  manual_steer_sender.py  dependency: TargetLink (UDP steer link), clamp, angle caps
device-side/
  manual_steer_writer.py  UDP 5557 -> /tmp/manual_steer.json  (deploy to opendbc_repo/.../byd/)
  acc_writer.py           TCP 5558 -> /tmp/acc_cmd.json
```
md5: manual_control.py `c2f08e5d`, manual_steer_sender.py `2ca4bfd1`, acc_writer.py `4c54dbc5`,
manual_steer_writer.py `9ee6b468`.

## Commands

**Check both writers:**
```
ssh kommu@<ip> '
echo -n "steer 5557: "; ss -lun | grep -q :5557 && echo UP || echo DOWN
echo -n "acc   5558: "; ss -ltn | grep -q :5558 && echo UP || echo DOWN'
```
**Run both writers (detached, idempotent):**
```
ssh kommu@<ip> '
BYD=/data/openpilot/opendbc_repo/opendbc/car/byd
PY="env PYTHONPATH=/data/openpilot /usr/local/venv/bin/python3"
ss -lun | grep -q :5557 || setsid $PY $BYD/manual_steer_writer.py >/tmp/steer_writer.log 2>&1 </dev/null &
ss -ltn | grep -q :5558 || setsid $PY $BYD/acc_writer.py       >/tmp/acc_writer.log   2>&1 </dev/null &
sleep 2; ss -lun|grep :5557; ss -ltn|grep :5558'
```
**Open the combined dashboard:**
```
python3 manual_control.py --host <ip>                                   # keyboard
python3 manual_control.py --host <ip> --joystick \
    --acc-joy 0 --acc-axis 1 --steer-joy 1 --steer-axis 0 \
    --acc-toggle 5 --steer-toggle 5                                     # gamepads
python3 manual_control.py --host <ip> --detect                         # find joy indices/axes/buttons
```

## Controls
Keyboard: `a/d` or `←/→` = steer · `w/s` or `↑/↓` = accel/decel · `m` = steer override · `h` = high
range (±210°) · `o` = ACC override · `space` = ACC inactive · `q`/`ESC` = quit.

Joystick (per request): **ACC = Y-axis of one stick, STEER = X-axis of another** (up = accelerate,
right = +deg). Override buttons arm each half. Axis/button numbers vary by controller — run
`--detect` first. Deadzone default 0.08; `--acc-invert` / `--steer-invert` if a stick is reversed.

Dashboard: two panels — STEER (commanded angle, override NORM/HIGH, measured, link) and ACC
(commanded raw/physical, override, dial tick, aEgo/vEgo, link).

## Safety
- Both overrides start **OFF**; connecting arms nothing. Press to engage each.
- **Dead-man** on both: stop streaming (quit / window close / link drop) → `/tmp` files go stale →
  the hooks fall back to stock. Both only reach the car while openpilot is engaged (`lat_active`).
- The **real brake pedal overrides ACC** at all times. ACC is clamped to ±20 (device hook), steering
  to the firmware angle limit. Empty area, low speed, a second person on the controls.
- Disarm the synth-ACC (`synthctl.sh <ip> disarm`) and remove `/tmp` enables when done.
