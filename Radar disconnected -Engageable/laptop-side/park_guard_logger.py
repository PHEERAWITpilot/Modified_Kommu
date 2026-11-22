#!/usr/bin/env python3
# Parked guard-check logger -- FILE-BASED (no reliance on the ssh terminal). READ-ONLY, no TX.
# Records every ICC (LKAS_ON_BTN) rising edge with the engage inputs + result, plus every change of
# cruiseState.enabled. Writes JSON to /tmp/park_guard.json; status to /tmp/park_guard_status.
import json, time
import cereal.messaging as m

CAP_S = 120.0
OUT = "/tmp/park_guard.json"; STATUS = "/tmp/park_guard_status"
PCM_BUTTONS = 0x3B0; ICC_BYTE, ICC_SH = 0, 6   # LKAS_ON_BTN = bit6, byte0

sm = m.SubMaster(["carState", "selfdriveState", "carControl", "can"])
icc_prev = 0
presses = []          # each ICC rising edge: inputs + result
enabled_changes = []  # (t, enabled)
last_enabled = None
engaged_while_parked = 0

open(STATUS, "w").write("LOGGING cap=%ds (press ICC in P, then D+brake)\n" % CAP_S)
t0 = time.time()
while time.time() - t0 < CAP_S:
    sm.update(50)
    now = round(time.time() - t0, 2)
    icc = 0
    if sm.updated["can"]:
        for c in sm["can"]:
            if c.address == PCM_BUTTONS:
                src = getattr(c, "src", getattr(c, "bus", 0))
                if src < 128 and len(c.dat) > ICC_BYTE:
                    icc = (bytes(c.dat)[ICC_BYTE] >> ICC_SH) & 1
    try:
        cs = sm["carState"]; cc = sm["carControl"]
        gear = str(cs.gearShifter); brake = int(cs.brakePressed); veg = round(float(cs.vEgo), 2)
        standstill = int(cs.standstill)
        canv = int(cs.canValid); av = int(cs.cruiseState.available); en = int(cs.cruiseState.enabled)
        latA = int(cc.latActive)
        if en != last_enabled:
            enabled_changes.append([now, en]); last_enabled = en
        if icc and not icc_prev:
            rec = dict(t=now, gear=gear, brake=brake, vEgo=veg, standstill=standstill,
                       canValid=canv, available=av, enabled=en, latActive=latA)
            presses.append(rec)
            if en:
                engaged_while_parked += 1
        icc_prev = icc
    except Exception:
        pass
    time.sleep(0.02)

out = dict(cap_s=CAP_S, icc_presses=presses, enabled_changes=enabled_changes,
           n_presses=len(presses), engaged_while_parked=engaged_while_parked,
           verdict_guard_held=(len(presses) > 0 and engaged_while_parked == 0))
open(OUT, "w").write(json.dumps(out, indent=2))
open(STATUS, "w").write("DONE presses=%d engaged_while_parked=%d guard_held=%s\n"
                        % (len(presses), engaged_while_parked, out["verdict_guard_held"]))
