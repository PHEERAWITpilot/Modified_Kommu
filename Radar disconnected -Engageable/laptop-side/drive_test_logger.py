#!/usr/bin/env python3
# Drive-test logger -- FILE-BASED, READ-ONLY (no TX). Captures the live engage/disengage timeline.
# ICC is decoded the carstate way (hold last PCM_BUTTONS value; don't reset per cycle) so rising
# edges match what carstate sees. Records: every ICC rising edge with context, every change of
# (enabled, latActive), and when disengaging, the likely cause. Writes /tmp/drive_test.json.
import json, time
import cereal.messaging as m

CAP_S = 240.0
OUT = "/tmp/drive_test.json"; STATUS = "/tmp/drive_test_status"
PCM_BUTTONS = 0x3B0; ICC_BYTE, ICC_SH = 0, 6

sm = m.SubMaster(["carState", "selfdriveState", "carControl", "can"])
icc_held = 0; icc_prev = 0
presses = []
transitions = []     # (t, enabled, latActive, gear, brake, gas, vEgo, note)
last_en = None; last_lat = None

def ctx(now, note=""):
    cs = sm["carState"]; cc = sm["carControl"]
    return dict(t=now, enabled=int(cs.cruiseState.enabled), latActive=int(cc.latActive),
                gear=str(cs.gearShifter), brake=int(cs.brakePressed), gas=int(cs.gasPressed),
                vEgo=round(float(cs.vEgo), 2), steerAngle=round(float(cs.steeringAngleDeg), 1),
                canValid=int(cs.canValid), available=int(cs.cruiseState.available), note=note)

open(STATUS, "w").write("LOGGING cap=%ds (drive, then engage/disengage tests)\n" % CAP_S)
t0 = time.time()
while time.time() - t0 < CAP_S:
    sm.update(50)
    now = round(time.time() - t0, 2)
    # ICC held-value decode (matches carstate: parser retains last value between frames)
    if sm.updated["can"]:
        for c in sm["can"]:
            if c.address == PCM_BUTTONS:
                src = getattr(c, "src", getattr(c, "bus", 0))
                if src < 128 and len(c.dat) > ICC_BYTE:
                    icc_held = (bytes(c.dat)[ICC_BYTE] >> ICC_SH) & 1
    try:
        cs = sm["carState"]; cc = sm["carControl"]
        en = int(cs.cruiseState.enabled); lat = int(cc.latActive)
        if icc_held and not icc_prev:
            presses.append(ctx(now, "ICC_press"))
        icc_prev = icc_held
        if en != last_en or lat != last_lat:
            note = ""
            if last_en == 1 and en == 0:   # just disengaged -- guess cause
                if cs.brakePressed: note = "disengage:BRAKE"
                elif icc_held: note = "disengage:ICC"
                else: note = "disengage:other"
            elif last_en == 0 and en == 1:
                note = "ENGAGE"
            transitions.append(ctx(now, note))
            last_en, last_lat = en, lat
    except Exception:
        pass
    time.sleep(0.02)

out = dict(cap_s=CAP_S, icc_presses=presses, transitions=transitions,
           n_presses=len(presses), n_engages=sum(1 for t in transitions if t["note"] == "ENGAGE"))
open(OUT, "w").write(json.dumps(out, indent=2))
open(STATUS, "w").write("DONE presses=%d engages=%d transitions=%d\n"
                        % (len(presses), out["n_engages"], len(transitions)))
