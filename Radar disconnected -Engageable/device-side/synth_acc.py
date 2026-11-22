"""Synthetic-ACC for BYD with the radar/ACC module physically disconnected.

Background
----------
With the radar/ACC module unplugged, its CAN messages (ACC_CMD 0x32E, ACC_HUD_ADAS 0x32D) never
arrive. openpilot then (a) marks CAN invalid -- the pt CANParser subscribes those at a fixed rate,
so their absence sets can_valid False, which blocks every engage event -- and (b) can never read
CRUISE_STATE==3, so cruiseState.enabled stays False. Replaying the frames on the bus does NOT help:
openpilot does not receive its own TX, so carstate never sees them.

This module lets openpilot engage *laterally* without the radar, as a self-contained, armed-gated
state machine. It is LATERAL-ONLY: openpilot steers; the DRIVER controls throttle and brake. There
is no longitudinal control (the radar that did ACC is gone), so pressing the accelerator does NOT
disengage -- the driver is expected to be on the throttle the whole time.

Engage model (matches the stock ICC button feel)
------------------------------------------------
- The ICC button is PCM_BUTTONS.LKAS_ON_BTN (confirmed on this car).
- A rising edge toggles the latch. It may only turn ON when the engage guard passes:
  gear in DRIVE, moving (v_ego > engage_min_speed), and not braking. It may turn OFF any time.
- Instant disengage (hard clears, every cycle): brake pressed, door open, seatbelt unlatched.
- Accelerator does NOT disengage (lateral-only; the driver drives on the throttle).

Arming
------
Persistent, file-backed (survives reboot -- required, because card is only_onroad and is started at
boot before /tmp exists). Armed iff the JSON config at CONFIG_PATH has "armed": true. Absent or
unreadable -> disarmed -> this module is a no-op and carstate behaves exactly like stock.

Single source of truth
----------------------
CarState owns the one SynthAcc instance and exposes `synth_armed` / `synth_engaged`. CarController
reads those off CS (it does not re-read the file or recompute), so the framework-enable half
(cruiseState -> CC.latActive) and the BYD LKA-latch half stay in sync by construction.
"""
import json
import os

CONFIG_PATH = "/data/kommu_synth_acc.json"
DEFAULT_ENGAGE_MIN_SPEED = 0.5   # m/s; must be moving at least this fast to turn the latch ON
_POLL_FRAMES = 50                # re-read the config at ~2 Hz (carstate runs ~100 Hz)


def _read_config(path=CONFIG_PATH):
    """Return (armed, engage_min_speed). Never raises; missing/garbage -> disarmed defaults."""
    try:
        with open(path) as f:
            cfg = json.load(f)
        return bool(cfg.get("armed", False)), float(cfg.get("engage_min_speed_ms", DEFAULT_ENGAGE_MIN_SPEED))
    except Exception:
        return False, DEFAULT_ENGAGE_MIN_SPEED


def armed_at_boot(path=CONFIG_PATH):
    """One-shot check for CarState.get_can_parser (runs once at card start)."""
    return _read_config(path)[0]


class SynthAcc:
    def __init__(self, path=CONFIG_PATH):
        self._path = path
        self._poll = 0
        self.armed, self.engage_min_speed = _read_config(path)
        self.icc_prev = False
        self.latch = False

    def _refresh_arm(self):
        self._poll += 1
        if self._poll >= _POLL_FRAMES:
            self._poll = 0
            self.armed, self.engage_min_speed = _read_config(self._path)
            if not self.armed:
                self.latch = False
        return self.armed

    def update(self, icc_btn, brake_pressed, gear_drive, v_ego, standstill, door_open, belt_unlatched):
        """Advance the latch and return (available, enabled). Call every carstate cycle.

        When disarmed, returns (None, None) and the caller must leave stock behavior untouched.
        """
        if not self._refresh_arm():
            self.icc_prev = False
            self.latch = False
            return None, None

        icc = bool(icc_btn)
        rising = icc and not self.icc_prev
        self.icc_prev = icc

        # engage guard: may turn ON only in drive, moving, and not braking; may turn OFF any time
        can_engage_on = bool(gear_drive) and (v_ego > self.engage_min_speed) and not brake_pressed and not standstill
        if rising:
            if self.latch:
                self.latch = False
            elif can_engage_on:
                self.latch = True

        # hard clears -- instant disengage (accelerator is NOT here, by design)
        if brake_pressed or door_open or belt_unlatched:
            self.latch = False

        return True, self.latch
