# ManualACC20 — manual longitudinal (±20) by injecting ACC_CMD, radar disconnected (2026-11-22)

Human-driven **speed control** for the BYD Dolphin, the longitudinal twin of ManualSteering: a
laptop dashboard streams a desired acceleration which a carcontroller hook injects as a real stock
`ACC_CMD` (0x32E) frame onto bus0. **Confirmed on-car:** with the radar/ACC module unplugged, the ESC
**obeys** the injected command and actually decelerates and accelerates the car.

Builds on **`Radar disconnected -Engageable`** (the synth-ACC pipeline): the injection only reaches
the ESC while openpilot is engaged (`lat_active`), which that pipeline provides via the ICC button.
Deploy that first.

## Result (2026-11-22, on-car)
- Decel (raw < 100): car decelerates, proportional to the command (−5 = slow, scales up).
- Accel (raw > 100): car accelerates (once the ±20 hook was actually loaded — needs a reboot to pick
  up hook changes; the first accel attempt failed only because the old −5/0 hook was still running).
- Panda already allows 0x32E TX for SEAL (param 2); its longitudinal check permits raw [20,135] =
  physical [−80,+35]. Stock ACC itself used ~[−40,+23], so ±20 is within the car's normal range.

## How the frame is built
The hook emits a **real stock 0x32E frame** (decel from the `engstop` capture, accel from
`can_logs/20261027-093751`) matching the requested `ACCEL_CMD`, re-stamping only `COUNTER` (byte6 low
nibble) and `CHECKSUM` (byte7, authoritative `byd_checksum`). Every other bit — `ENGAGE_BIT`,
`ACC_CONTROLLABLE_AND_ON`, `ACCEL_FACTOR`/`DECEL_FACTOR`, SET_ME constants — is exactly what the car
obeyed before. `ACCEL_CMD` encoding: `0|8@1+ (1,-100)` → physical = raw − 100 (100 = inactive/hold,
NOT stop; lower = decel, higher = accel). Templates cover raw 80–120 = **physical −20..+20**.

## Layout
```
device-side (deploy to opendbc_repo/opendbc/car/byd/):
  acc_inject_hook.py     acc_cmd_frames hook (gated, governed, dead-man); checksum self-test + gate tests
  acc_cmd_templates.csv  38 real stock 0x32E frames, raw 80–120
  acc_writer.py          TCP -> /tmp/acc_cmd.json, manages /tmp/ACC_INJECT_ENABLE (device dead-man half)
  carcontroller.py       synth_acc carcontroller + the acc_inject hook call
  carcontroller.patch    reviewable diff: synth_acc base -> +acc_inject
laptop-side:
  acc_sender.py          pygame dashboard: DESIRED vs COMMANDING, commanded-vs-aEgo gauges, ±20
  acc_sender_term.py     terminal fallback (no display needed)
```

## md5
| file | md5 |
|------|-----|
| acc_inject_hook.py | `ba0f97f3` |
| acc_cmd_templates.csv | `4e250e3d` |
| acc_writer.py | `4c54dbc5` |
| carcontroller.py (synth_acc 3f606f94 + acc hook) | `78e2d19a` |
| acc_sender.py | `d6c36dbe` |

## Safety gates (hook; all required every cycle, else emit nothing)
1. `/tmp/ACC_INJECT_ENABLE` present (writer touches on connect, removes on disconnect).
2. `/tmp/acc_cmd.json` fresh < 0.3 s — **dead-man**: sender stops → stale → hook stops → ESC reverts.
3. `lat_active` — only while openpilot is engaged (and moving).
4. **Hard governor** clamps `ACCEL_CMD` to raw [80,120] = physical [−20,+20]; the sender streams but
   cannot exceed it. The real brake pedal overrides the ESC at all times.

## Deploy
```
# 1) deploy the Radar-disconnected synth-ACC pipeline first (arm + reboot)
# 2) this tool:
scp device-side/acc_inject_hook.py device-side/acc_cmd_templates.csv device-side/acc_writer.py \
    kommu@<ip>:/data/openpilot/opendbc_repo/opendbc/car/byd/
scp device-side/carcontroller.py kommu@<ip>:/data/openpilot/opendbc_repo/opendbc/car/byd/cam_lka/
# reboot (card is only_onroad; hook changes load only at boot)
```

## Run
```
# device:  env PYTHONPATH=/data/openpilot /usr/local/venv/bin/python3 .../byd/acc_writer.py
# laptop:  python3 laptop-side/acc_sender.py --host <ip>
# in car:  drive slowly, press ICC to engage (lat_active), then in the dashboard:
#   o = OVERRIDE on   s/down = decel -1 (to -20)   w/up = accel +1 (to +20)
#   space = INACTIVE(0)   q/ESC = quit (dead-man)
```
Dashboard shows DESIRED (what you dialed) vs COMMANDING (what's on the wire; inactive until OVERRIDE
on) and a commanded-vs-measured-aEgo gauge for calibration.

## ⚠️ Safety
- Longitudinal = the car brakes/accelerates itself. ±20 is firm; **step up one notch at a time** and
  watch aEgo. Keep a foot over the real brake (it always overrides). Empty area, low speed, a second
  person on the keyboard. Hook changes need a reboot to take effect.
- Disarm the synth-ACC (`synthctl.sh <ip> disarm`) when not testing — it bypasses the elm fallback.
