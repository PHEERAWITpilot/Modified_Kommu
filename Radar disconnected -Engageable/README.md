# Radar disconnected — Engageable (2026-11-22)

ICC-button lateral engage with the radar/ACC module disconnected.

Lets the BYD Dolphin port (bumpbump, cam_lka) engage **lateral steering** on the ICC button when
the radar/ACC module is physically unplugged. **Lateral-only**: openpilot steers; the **driver
controls throttle and brake** throughout. There is no longitudinal control — the ACC brain is the
disconnected radar.

Unlike the radar-replay approach (replaying 0x32D on the bus), this does **not** rely on CAN at all:
openpilot never receives its own TX, so a replayed 0x32D is invisible to carstate. The engage is
synthesised in software, and the one remaining CAN dependency the Panda firmware still had is removed.

## Two walls, both cleared

With the radar disconnected, 0x32E (ACC_CMD) and 0x32D (ACC_HUD_ADAS) never arrive. That blocks
engage in **two independent places**:

1. **Software (carstate).** The pt `CANParser` subscribes those two at a fixed rate; their absence
   sets `canValid=False`, and `selfdrived` gates every engage event on `canValid`. Also
   `CRUISE_STATE` (the engage signal) is never seen. → blocks everything.
2. **Panda firmware (byd.h).** For SEAL (safetyParam 2), `byd_rx_checks_alt` *required* 0x32D (813)
   at 50 Hz. Missing → `safetyRxChecksInvalid=True` → `controlsMismatch` → engage blocked even though
   `byd_relax_controls` forces `controls_allowed`. This is the firmware twin of the canValid problem;
   the software patch cannot reach it.

## Layout

```
device-side/
  synth_acc.py        NEW module  -> opendbc_repo/opendbc/car/byd/synth_acc.py
  carstate.py         patched     -> opendbc_repo/opendbc/car/byd/cam_lka/carstate.py
  carstate.patch      reviewable diff vs stock
  carcontroller.py    patched     -> opendbc_repo/opendbc/car/byd/cam_lka/carcontroller.py
  carcontroller.patch reviewable diff vs stock
  byd.h               patched     -> opendbc_repo/opendbc/safety/modes/byd.h  (needs Panda reflash)
  byd.h.patch         reviewable diff vs baseline
laptop-side/
  deploy.sh           deploy / rollback / verify the 3 software files (md5-checked)
  synthctl.sh         arm / disarm / status  (persistent /data/kommu_synth_acc.json)
  test_synth_acc.py   24 offline unit tests for the state machine
  park_guard_logger.py  parked guard-check logger (engage must NOT fire while parked)
  drive_test_logger.py  live engage/disengage timeline logger
```

## File md5s

| file | stock / baseline | patched |
|------|------------------|---------|
| `synth_acc.py` (new) | — | `663ec99d` |
| `cam_lka/carstate.py` | `77c1692a` | `dc2668dd` |
| `cam_lka/carcontroller.py` | `e7798fb5` | `3f606f94` |
| `safety/modes/byd.h` | `3de8397d` | `f17edd73` |
| Panda firmware `panda_h7.bin.signed` | `08f516d8` | `d9879db9` |

## What the patches do

- **`synth_acc.py`** — the whole state machine (arming, ICC latch, engage guard, disengage). Pure
  logic, no cereal/CAN deps, 24 unit tests. CarState owns the one instance and exposes
  `synth_armed` / `synth_engaged`.
- **`carstate.py`** — when armed: subscribe 0x32E/0x32D rate-unchecked (`nan`) so their absence no
  longer invalidates CAN; force `cruiseState.available=True`; drive `cruiseState.enabled` from the
  ICC latch. **Disarmed → byte-for-byte stock.**
- **`carcontroller.py`** — when armed, the BYD LKA-active latch follows `CS.synth_engaged` (single
  source of truth) so the framework-enable half and the LKA half cannot desync.
- **`byd.h`** — comment 0x32D (813) out of the param-2 `byd_rx_checks_alt` so `safetyRxChecksInvalid`
  stays False with the radar gone. `byd_relax_controls` (already set for param 2) keeps
  `controls_allowed`; the engage grant comes from the ICC button (`icc_pressed`, already in byd.h)
  plus the carstate synth-ACC. Other rx_checks (287/496/508/834/944) are untouched, as is param 4.

## Engage model

- **ICC button = `PCM_BUTTONS.LKAS_ON_BTN`** (bit6 of byte0, addr 944/0x3B0) — confirmed on this car.
- Rising edge **toggles** the latch. Turns **ON only** when: gear **D** + **moving**
  (`v_ego > engage_min_speed`, default 0.5 m/s) + **not braking**. Turns **OFF** any time.
- **Instant disengage:** brake, door open, seatbelt unlatched. **Accelerator does NOT disengage**
  (lateral-only). Parked, steering still cannot move (carcontroller keeps its `not standstill` guard).

## Arming (persistent)

`/data/kommu_synth_acc.json` → `{"armed": true, "engage_min_speed_ms": 0.5}`. Persistent because
`card` is `only_onroad` and starts at boot, before `/tmp` exists; the canValid fix is read once at
card start. Disarmed restores the stock `elm` fallback (CAN invalid → car does not fingerprint).

## Deploy procedure

Software (3 files):
```
./laptop-side/deploy.sh   <ip> deploy        # backup + push + md5-verify
./laptop-side/synthctl.sh <ip> arm           # write armed config
# reboot  (card is only_onroad -> loads new code only at boot; pandad also reflashes here)
./laptop-side/deploy.sh   <ip> verify        # expect canValid=1 available=1 enabled=0
```

Panda firmware (byd.h) — needed for `controls_allowed`, else `controlsMismatch` blocks TX:
```
scp byd.h kommu@<ip>:/data/openpilot/opendbc_repo/opendbc/safety/modes/byd.h
ssh kommu@<ip> 'cd /data/openpilot && PATH=/usr/local/venv/bin:$PATH VIRTUAL_ENV=/usr/local/venv \
    PYTHONPATH=/data/openpilot /usr/local/venv/bin/scons -j4 panda/board/obj/panda_h7.bin.signed'
# reboot -> pandad flashes the new signed firmware (signature mismatch); do NOT interrupt the boot
```
Signed with `panda/certs/debug` (the bootstub accepts debug + release keys). After reboot verify:
`safetyRxChecksInvalid=False`, `controlsAllowed=True`, no `controlsMismatch`.

Rollback: `deploy.sh <ip> rollback` (restores stock carstate/carcontroller, removes synth_acc.py,
disarms) and re-flash the baseline Panda firmware (`byd.h` 3de8397d), then reboot.

## Verification status (2026-11-22)

- Offline: `test_synth_acc.py` 24/24; integration against live opendbc — armed `canValid=True
  available=1 enabled=0`, disarmed `canValid=False available=0` (stock).
- Parked guard check (both before and after the firmware flash): ICC pressed in P and in D+brake →
  `enabled` stayed 0 every time (`guard_held=True`).
- Post-flash panda: `safetyModel=byd param=2 controlsAllowed=True safetyRxChecksInvalid=False`,
  `controlsMismatch` gone.
- **Live drive test: pending.**

## ⚠️ Safety

- Armed persists across reboots and **bypasses the `elm` safety fallback** (the Panda comes up in
  full `byd` control mode with the radar gone). The engage guard + standstill guard + disengage logic
  are then the only safety net. **Disarm (`synthctl.sh <ip> disarm`) when not actively testing.**
- No longitudinal: openpilot will not brake or accelerate — that is entirely on the driver.
- The brake is the primary, always-instant disengage. Confirm it before trusting the system.
- The byd.h change removes one Panda rx_check (0x32D) for SEAL; this is intentional for the
  radar-disconnected case and reduces Panda-side validation by one message.
