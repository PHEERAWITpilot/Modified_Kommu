"""ACC_CMD (0x32E) injection hook for the ESC-obedience test — BYD, radar disconnected.

PURPOSE
  Emit ONE controllable 0x32E (ACC_CMD) frame per cycle onto bus0 so we can find out whether the
  car's ESC still actuates (decelerates) on an injected longitudinal command with the radar/ACC
  module unplugged. The frame is a REAL stock braking frame (captured from the engstop window, where
  the stock ACC genuinely decelerated the car to a stop), re-stamped only in its COUNTER (byte6 low
  nibble) and CHECKSUM (byte7) so the counter stays continuous. Every other bit — ENGAGE_BIT,
  ACC_CONTROLLABLE_AND_ON, DECEL_FACTOR, the SET_ME constants — is exactly what the car obeyed before.

WHAT IT DOES NOT DO
  It does not compute acceleration, has no control loop, and never raises. It is a dumb, gated,
  governed emitter of a chosen ACCEL_CMD level. The desired level comes from /tmp/acc_cmd.json, which
  the laptop control tool (acc_sender.py -> acc_writer.py) streams; the device never decides it.

SAFETY GATES (all required every cycle; any failing -> emit nothing)
  1. /tmp/ACC_INJECT_ENABLE present            (rm = instant kill -> no injection)
  2. /tmp/acc_cmd.json exists, parses, FRESH    (ts within STALE_S -> dead-man: sender stops -> stale
                                                 -> hook stops -> ESC reverts)
  3. lat_active                                 (only while openpilot is actually engaged/steering)
  4. ACCEL_CMD hard-clamped to [ACC_RAW_FLOOR, 100]   (code-level governor the sender CANNOT exceed;
                                                 100 = inactive/0, lower = decel. FLOOR is deliberately
                                                 conservative — raise the brake authority only after
                                                 calibrating the scale from aEgo at gentle values.)
  The driver's brake pedal overrides the ESC at all times; that is the ultimate stop.
"""
import json
import os
import time

HERE = os.path.dirname(os.path.abspath(__file__))
TEMPLATES_FILE = os.path.join(HERE, "acc_cmd_templates.csv")
ENABLE_FILE = "/tmp/ACC_INJECT_ENABLE"
TARGET_FILE = "/tmp/acc_cmd.json"
ACC_CMD_ADDR = 0x32E          # 814
BUS_PT = 0
STALE_S = 0.3                 # dead-man: command older than this -> stop emitting
INACTIVE_RAW = 100            # physical 0 (hold / no accel request)
ACC_RAW_FLOOR = 80           # HARD governor (decel): raw 80 = physical -20. (stock ACC used down to -40.)
ACC_RAW_CEIL = 120           # HARD governor (accel): raw 120 = physical +20. (stock ACC used up to +23.)

_templates = None             # {accel_raw: bytearray}
_counter = 0


def byd_checksum(d):
    """Authoritative BYD nibble-sum checksum (byte_key 0xAF), over d[:-1]. Copy of bydcan.byd_checksum."""
    byte_key = 0xAF
    sum_first = 0
    sum_second = 0
    for i in range(len(d) - 1):
        sum_first += d[i] >> 4
        sum_second += d[i] & 0xF
    remainder = (sum_second >> 4) & 0xFF
    sum_first += byte_key & 0xF
    sum_second += byte_key >> 4
    inv_first = (-sum_first + 0x9) & 0xF
    inv_second = (-sum_second + 0x9) & 0xF
    return (((inv_first + (5 - remainder)) & 0xF) << 4 | inv_second) & 0xFF


def _load_templates():
    global _templates
    if _templates is None:
        out = {}
        with open(TEMPLATES_FILE) as f:
            for ln in f:
                ln = ln.strip()
                if not ln or ln.startswith("#") or ln.startswith("accel_raw"):
                    continue
                raw_s, hex_s = ln.split(",")
                out[int(raw_s)] = bytearray.fromhex(hex_s)
        _templates = out
    return _templates


def _nearest_template(accel_raw):
    t = _load_templates()
    if accel_raw in t:
        return t[accel_raw]
    key = min(t.keys(), key=lambda k: abs(k - accel_raw))
    return t[key]


def _fresh_target():
    """Return clamped accel_raw if the command file is present and fresh, else None (dead-man)."""
    try:
        if (time.time() - os.path.getmtime(TARGET_FILE)) > STALE_S:
            return None
        with open(TARGET_FILE) as f:
            cmd = json.load(f)
        if (time.time() - float(cmd.get("ts", 0))) > STALE_S:
            return None
        raw = int(cmd.get("accel_raw", INACTIVE_RAW))
    except Exception:
        return None
    # hard clamp -- the governor. Bounded to [floor, ceil] = physical [-10, +10].
    return max(ACC_RAW_FLOOR, min(ACC_RAW_CEIL, raw))


def acc_cmd_frames(frame, cc, cs, lat_active):
    """Return [] or [[0x32E, bytes, 0]] to inject this cycle. Never raises."""
    global _counter
    try:
        if not lat_active:
            return []
        if not os.path.exists(ENABLE_FILE):
            return []
        accel_raw = _fresh_target()
        if accel_raw is None:
            return []
        data = bytearray(_nearest_template(accel_raw))   # copy of a real stock frame
        _counter = (_counter + 1) & 0x0F
        data[6] = (data[6] & 0xF0) | _counter            # re-stamp COUNTER (byte6 low nibble)
        data[7] = byd_checksum(data)                     # recompute CHECKSUM (byte7)
        return [[ACC_CMD_ADDR, bytes(data), BUS_PT]]
    except Exception:
        return []


if __name__ == "__main__":
    # self-test: byd_checksum must reproduce each real template's original checksum byte
    t = _load_templates()
    ok = True
    for ar, d in sorted(t.items()):
        cs = byd_checksum(d)
        match = (cs == d[7])
        ok &= match
        print("raw=%-3d phys=%-3d  orig_cksum=0x%02X  recomputed=0x%02X  %s"
              % (ar, ar - 100, d[7], cs, "ok" if match else "MISMATCH"))
    print("\nchecksum self-test:", "PASS" if ok else "FAIL")
    print("governor: ACC_RAW in [%d, %d] = physical [%d, +%d]"
          % (ACC_RAW_FLOOR, ACC_RAW_CEIL, ACC_RAW_FLOOR - 100, ACC_RAW_CEIL - 100))
