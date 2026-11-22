"""Offline unit tests for synth_acc.SynthAcc. Pure logic -- no device, no cereal, no CAN.
    python3 test_synth_acc.py
"""
import json
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import synth_acc as S

_p = _f = 0
def ck(name, cond):
    global _p, _f
    print(("ok   " if cond else "FAIL ") + name)
    _p += bool(cond); _f += (not cond)

def cfg(armed=True, speed=0.5):
    fd, path = tempfile.mkstemp(suffix=".json")
    with os.fdopen(fd, "w") as f:
        json.dump({"armed": armed, "engage_min_speed_ms": speed}, f)
    return path

# convenience: default "driving" inputs (in D, moving, no brake/door/belt)
def drive(icc=0, brake=0, gear_drive=True, v=5.0, standstill=False, door=0, belt=0):
    return dict(icc_btn=icc, brake_pressed=brake, gear_drive=gear_drive, v_ego=v,
                standstill=standstill, door_open=door, belt_unlatched=belt)

def press(sa, **kw):
    """One ICC rising edge: low, high (returns the high-cycle result), low."""
    sa.update(**drive(icc=0, **kw))
    r = sa.update(**drive(icc=1, **kw))
    sa.update(**drive(icc=0, **kw))
    return r


def test_disarmed_is_noop():
    sa = S.SynthAcc(cfg(armed=False))
    a, e = sa.update(**drive(icc=1))
    ck("disarmed -> (None, None)", a is None and e is None)
    ck("disarmed -> latch stays False", sa.latch is False)
    # even repeated presses do nothing
    for _ in range(5):
        press(sa)
    ck("disarmed -> presses never engage", sa.latch is False)

def test_engage_and_toggle():
    sa = S.SynthAcc(cfg())
    a, e = press(sa)                      # press#1 while driving -> engage
    ck("armed+driving: 1st ICC press engages", a is True and e is True and sa.latch)
    a, e = press(sa)                      # press#2 -> disengage
    ck("2nd ICC press disengages", e is False and not sa.latch)
    a, e = press(sa)                      # press#3 -> engage again
    ck("3rd ICC press re-engages", e is True and sa.latch)

def test_engage_guard():
    # not in drive
    sa = S.SynthAcc(cfg())
    press(sa, gear_drive=False)
    ck("guard: not in D -> no engage", not sa.latch)
    # braking
    sa = S.SynthAcc(cfg())
    press(sa, brake=1)
    ck("guard: braking -> no engage", not sa.latch)
    # too slow / standstill
    sa = S.SynthAcc(cfg(speed=0.5))
    press(sa, v=0.2, standstill=False)
    ck("guard: below min speed -> no engage", not sa.latch)
    sa = S.SynthAcc(cfg())
    press(sa, v=0.0, standstill=True)
    ck("guard: standstill -> no engage", not sa.latch)

def test_toggle_off_allowed_anytime():
    # engage while driving, then come to a stop and press ICC -> must still be able to turn OFF
    sa = S.SynthAcc(cfg())
    press(sa)
    ck("engaged while moving", sa.latch)
    a, e = press(sa, v=0.0, standstill=True, gear_drive=True)   # stopped
    ck("can toggle OFF at standstill", not sa.latch)

def test_brake_instant_disengage():
    sa = S.SynthAcc(cfg())
    press(sa)
    ck("engaged", sa.latch)
    a, e = sa.update(**drive(brake=1))        # brake held (no ICC edge)
    ck("brake -> instant disengage", e is False and not sa.latch)

def test_gas_does_not_disengage():
    # the module has no accelerator input by design; staying engaged through normal driving (no brake)
    sa = S.SynthAcc(cfg())
    press(sa)
    ck("engaged", sa.latch)
    for _ in range(20):                        # keep driving: in D, moving, no brake
        a, e = sa.update(**drive(v=8.0))
    ck("stays engaged while driving on throttle (no brake)", e is True and sa.latch)

def test_door_belt_disengage():
    sa = S.SynthAcc(cfg())
    press(sa); ck("engaged", sa.latch)
    a, e = sa.update(**drive(door=1))
    ck("door open -> disengage", not sa.latch)
    sa = S.SynthAcc(cfg())
    press(sa)
    a, e = sa.update(**drive(belt=1))
    ck("seatbelt unlatched -> disengage", not sa.latch)

def test_runtime_disarm_clears_latch():
    path = cfg(armed=True)
    sa = S.SynthAcc(path)
    press(sa); ck("engaged while armed", sa.latch)
    # disarm via config, then let the poll pick it up
    with open(path, "w") as f:
        json.dump({"armed": False}, f)
    out = None
    for _ in range(S._POLL_FRAMES):
        out = sa.update(**drive(v=5.0))
    ck("runtime disarm -> (None,None) and latch cleared", out == (None, None) and not sa.latch)

def test_armed_at_boot():
    ck("armed_at_boot True",  S.armed_at_boot(cfg(armed=True)) is True)
    ck("armed_at_boot False", S.armed_at_boot(cfg(armed=False)) is False)
    ck("armed_at_boot missing-file False", S.armed_at_boot("/nonexistent/x.json") is False)


if __name__ == "__main__":
    for fn in list(globals().values()):
        if callable(fn) and getattr(fn, "__name__", "").startswith("test_"):
            fn()
    print("\n%d passed, %d failed" % (_p, _f))
    sys.exit(1 if _f else 0)
