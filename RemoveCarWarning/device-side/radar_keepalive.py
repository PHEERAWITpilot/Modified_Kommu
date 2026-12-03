"""radar_keepalive.py -- continuously replay the disconnected radar/ACC module's IDLE CAN frames so the
car's dashboard stops showing the "radar/ACC fault" warning, while synthetic-ACC drives the engage.

Unlike radar_replay.py (one-shot, parked, for the engaged-status experiment), this LOOPS forever and
runs while engaged + moving. It replays the d5 IDLE window (radar alive, ACC off: 0x32E ACCEL_CMD=0,
engage=0) verbatim -- real recorded payloads with their original checksums -- EXCEPT 0x32E, which is
EXCLUDED because the acc_inject hook owns 0x32E for speed control (two 0x32E transmitters would collide
on counter/checksum and risk bus-off). 0x32D (ACC_HUD idle) is kept; nothing else TXes it.

GATES (both required; else emit nothing):
  1. /data/kommu_radar_keepalive present (the keepalive enable).
  2. synthetic-ACC armed (/data/kommu_synth_acc.json "armed": true) -- which only happens with the
     radar physically DISCONNECTED. This is the safety interlock: keepalive can never fire in stock
     mode (radar connected), where it would collide with the real radar's own transmissions.

The frames TX on bus1 (radar) and bus0 (ACC); the panda byd.h RADAR-REPLAY TX whitelist already allows
these IDs. openpilot does not see its own TX, so this does NOT affect carstate -- it is purely for the
other ECUs (dashboard / cluster). READ-ONLY w.r.t. openpilot state.
"""
import json
import os
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ENABLE_FILE = "/data/kommu_radar_keepalive"
SYNTH_FLAG = "/data/kommu_synth_acc.json"
BUS_RADAR = 1
BUS_ACC = 0
EXCLUDE = {0x32E}                       # acc_inject owns ACC_CMD; never co-transmit it
CSV_RADAR = os.path.join(HERE, "d5_window.csv")       # bus1 radar IDs
CSV_ACC = os.path.join(HERE, "d5_window_bus0.csv")    # bus0 ACC IDs (idle)

_frames = None        # sorted [(offset_s, addr, data_bytes, bus)], 0x32E excluded
_dur = 0.0
_t0 = None
_idx = 0


def _load_one(path, bus):
    out = []
    try:
        with open(path) as f:
            for ln in f:
                ln = ln.strip()
                if not ln or ln.startswith("#") or ln.startswith("offset"):
                    continue
                off_ms, addr_s, hex_s = ln.split(",")
                addr = int(addr_s)
                if addr in EXCLUDE:
                    continue
                out.append((float(off_ms) / 1000.0, addr, bytes.fromhex(hex_s), bus))
    except Exception:
        pass
    return out


def _load():
    global _frames, _dur
    if _frames is None:
        fr = _load_one(CSV_RADAR, BUS_RADAR) + _load_one(CSV_ACC, BUS_ACC)
        fr.sort(key=lambda e: e[0])
        _frames = fr
        _dur = (fr[-1][0] if fr else 0.0) + 0.02
    return _frames


def _enabled():
    if not os.path.exists(ENABLE_FILE):
        return False
    try:
        with open(SYNTH_FLAG) as f:
            return bool(json.load(f).get("armed", False))   # interlock: only when synth-ACC armed (radar off)
    except Exception:
        return False


def radar_keepalive_frames(frame, cc, cs, lat_active):
    """Return [] or [[addr, bytes, bus], ...] due this cycle. Continuous loop. Never raises."""
    global _t0, _idx
    try:
        if not _enabled():
            _t0 = None
            return []
        fr = _load()
        if not fr:
            return []
        now = time.monotonic()
        if _t0 is None:
            _t0 = now; _idx = 0
        elapsed = now - _t0
        if elapsed >= _dur:          # loop: restart the window
            _t0 = now; _idx = 0; elapsed = 0.0
        out = []
        while _idx < len(fr) and fr[_idx][0] <= elapsed:
            _off, addr, data, bus = fr[_idx]
            out.append([addr, data, bus])
            _idx += 1
        return out
    except Exception:
        _t0 = None
        return []


if __name__ == "__main__":
    fr = _load()
    import collections
    byid = collections.Counter((a, b) for _, a, _, b in fr)
    print("loaded %d idle frames over %.1fs (0x32E excluded)" % (len(fr), _dur))
    print("IDs (bus:addr -> frame count):")
    for (a, b), n in sorted(byid.items(), key=lambda kv: (kv[0][1], kv[0][0])):
        print("  bus%d 0x%-4X : %d" % (b, a, n))
    print("enabled now:", _enabled())
