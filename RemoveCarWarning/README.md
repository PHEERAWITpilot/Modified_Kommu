# RemoveCarWarning — clear the dashboard radar/ACC fault warning while running radar-disconnected (2026-12-03)

With the radar/ACC module physically unplugged, the car's cluster shows a radar/ACC **fault warning**.
The `synth_acc` pipeline makes openpilot engage anyway (it patches openpilot's software + the panda), but
it never puts anything on the CAN bus, so the cluster still sees the radar missing and keeps warning.

`radar_keepalive` fixes the cosmetics: it **continuously replays the radar/ACC module's IDLE CAN frames**
so the cluster sees the radar "alive" and drops the warning. **On-car confirmed: the warning disappears.**
Cost measured: **+1-2 % of the card process CPU, no measurable change to overall CPU** — negligible.

## Why it's separate from, and complements, the earlier findings
- openpilot does NOT receive its own TX, so these replayed frames do **not** reach openpilot's carstate —
  they are purely for the **other ECUs (cluster/dashboard)**. (synth_acc handles openpilot; keepalive
  handles the dashboard. Two different audiences.)
- It replays the **d5 IDLE window** (radar alive, ACC off) verbatim — real recorded payloads with their
  original checksums — **looping forever** (unlike the one-shot radar_replay experiment).

## What it injects — and the one critical exclusion
15 IDs, continuously: bus1 `0x4B,0x110,0x111,0x120-0x125,0x154`; bus0 `0x137,0x295,0x2F6,0x32D,0x32F`.
**`0x32E` (ACC_CMD) is EXCLUDED** — the `acc_inject` hook (ManualACC20) owns 0x32E for speed control, and
two 0x32E transmitters would collide on counter/checksum and risk bus-off. All 15 IDs are already in the
panda `byd.h` RADAR-REPLAY TX whitelist, so none are TX-blocked.

## Safety interlock
`radar_keepalive_frames` emits only when **both**:
1. `/data/kommu_radar_keepalive` exists (the enable), **and**
2. synth-ACC is armed (`/data/kommu_synth_acc.json "armed": true`).
Condition 2 only holds with the radar physically disconnected, so keepalive can **never** fire in stock
mode (radar connected), where it would collide with the real radar's own transmissions.

## Integration into synth (`synthctl.sh`)
`synthctl.sh <ip> arm` now also enables keepalive (touches the flag); `disarm` disables it (removes it).
So arming the radar-disconnected mode gives you engage + a clean dashboard in one step. Toggle live
without a reboot: `touch` / `rm /data/kommu_radar_keepalive`.

## Files
```
device-side (deploy to opendbc_repo/opendbc/car/byd/):
  radar_keepalive.py     the continuous loop hook (cc8a1d03); self-test + gate/loop tests pass
  d5_window.csv          bus1 idle radar frames (real capture)
  d5_window_bus0.csv     bus0 idle ACC frames (real capture)
  carcontroller.py       acc_inject + the keepalive hook call (794eb32e)
  carcontroller.patch    reviewable diff: acc_inject 78e2d19a -> +radar_keepalive
laptop-side:
  synthctl.sh            arm/disarm now also toggles keepalive; status shows it
```

## Deploy (on top of Radar-disconnected + ManualACC20)
```
scp device-side/radar_keepalive.py device-side/d5_window.csv device-side/d5_window_bus0.csv \
    kommu@<ip>:/data/openpilot/opendbc_repo/opendbc/car/byd/
scp device-side/carcontroller.py kommu@<ip>:/data/openpilot/opendbc_repo/opendbc/car/byd/cam_lka/carcontroller.py
# reboot (card is only_onroad; loads the new carcontroller + module at boot)
# then: synthctl.sh <ip> arm   (enables engage + keepalive)  ->  watch the cluster: warning gone
```
Disable instantly if the cluster/ESC misbehaves: `rm /data/kommu_radar_keepalive` (takes effect next cycle).

## Depends on
`Radar disconnected -Engageable` (synth_acc + byd.h firmware) and `ManualACC20` (acc_inject). The
carcontroller here is the full stack: synth_acc + acc_inject + radar_keepalive.
