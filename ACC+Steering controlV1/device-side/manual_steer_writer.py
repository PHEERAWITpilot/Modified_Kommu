#!/usr/bin/env python3
# Kommu.AI — Manual Steering Target Writer (DEVICE SIDE, headless)
#
# WHY THIS EXISTS
#   The manual-steer SENDER (manual_steer_sender.py) needs a display + keyboard,
#   which the Kommu device does not have (headless; pygame falls back to a dummy
#   video driver and receives no key events). So the sender runs on the laptop
#   (INC), and this tiny writer runs ON THE DEVICE to land the target where the
#   carcontroller hook reads it.
#
#   Data flow:
#     [INC] manual_steer_sender.py  --(TCP {angle_deg, active})-->  [DEVICE] this writer
#         --> atomic write /tmp/manual_steer.json {angle_deg, ts=device clock, active}
#         --> carcontroller manual_steer_hook reads it (same machine, same /tmp)
#
# WHAT THIS IS (deliberately minimal — the "one number only" discipline)
#   * Receives a desired steering angle (float, degrees) plus an override-active
#     flag (bool) over a TCP socket.
#   * Stamps the timestamp WITH THE DEVICE'S OWN CLOCK at write time, so the
#     hook's freshness check (STALE_S=0.20) is measured device-clock-to-device-
#     clock. No cross-machine clock-sync concern.
#   * Atomically writes /tmp/manual_steer.json (temp + os.replace) so the hook
#     never reads a half-written file.
#   * Automates /tmp/MANUAL_STEER_ENABLE around the TCP connection lifecycle
#     (see ENABLE_FILE comment below) — no more manual touch/rm.
#
# WHAT THIS IS NOT
#   * It does NOT encode CAN, compute checksums, cycle counters, or open the
#     Panda. It carries ONE number (+ one flag) across the wire. All CAN/limit/
#     gating logic stays in the carcontroller + manual_steer_hook, unchanged.
#   * It does NOT gate on speed / lat_active — those gates live in the hook
#     (next to the actuation), on purpose. This writer is dumb about *content*:
#     it writes whatever fresh angle+active arrives. The hook decides whether
#     to USE it (including gate 2.5: active must be True).
#   * It cannot by itself move anything. With ENABLE_FILE absent (no session
#     connected) OR active=False (session connected but not overriding), the
#     hook no-ops regardless of what this writes.
#
# DEAD-MAN BEHAVIOUR (why stopping is safe)
#   The writer only writes when a fresh angle arrives from the sender. If the
#   sender stops (key released in hold mode still streams; but window close,
#   quit, or network drop stops the stream), NO new writes happen -> the file
#   goes stale within STALE_S -> the hook falls back to the stock planner angle.
#   Independently, disconnect/exit removes ENABLE_FILE -> instant revert even
#   before staleness kicks in. `rm /tmp/MANUAL_STEER_ENABLE` by hand still works
#   as a manual override-of-the-override, but should not be needed in normal use.
#
# RUN ON DEVICE (bukapilot can stay running — no Panda/USB conflict):
#   cd /data/openpilot
#   screen -S msteer
#   python3 manual_steer_writer.py            # listens on 0.0.0.0:5557
#   # Ctrl+A then D to detach — writer keeps running
#
# PROTOCOL (newline-delimited JSON, one object per line):
#   sender -> writer:  {"angle_deg": <float>, "active": <bool>}\n
#   The writer ignores any 'ts' the sender might send and stamps its own.
#   'active' defaults to False if absent (older sender / garbled field), so a
#   partial packet can never accidentally arm an override.
#   A line that fails to parse or lacks a numeric angle_deg is skipped (no write,
#   no crash) so a garbled packet cannot poison the target.
#
# No external deps beyond stdlib.

import argparse
import atexit
import json
import os
import select
import signal
import socket
import time

TARGET_FILE = "/tmp/manual_steer.json"

# This file means ONLY "a session is live" (a sender is currently connected,
# or was until process exit). It does NOT mean "actively overriding" — that
# is decided per-frame by the "active" flag inside TARGET_FILE, toggled by
# the driver on the sender side (key M). The writer automates this file
# purely around the TCP connection lifecycle: cleared at startup, touched on
# connect, removed on disconnect and on process exit. Gate 2.5 in
# manual_steer_hook.py is what actually decides whether substitution happens.
ENABLE_FILE = "/tmp/MANUAL_STEER_ENABLE"

# Two-tier caps — second enforcement gate (sender clamped first; hook clamps third).
# NORMAL: 110 deg — 110 deg margin to Panda max_angle 220 deg (byd.h max_angle=2200).
# HIGH:   210 deg — 10 deg margin to Panda max_angle 220 deg.
#   HIGH only applies when the sender sends high_range=True with active=True.
#   high_range=True with active=False is rejected here and treated as NORMAL.
WRITER_ABS_MAX_DEG_NORMAL = 110.0
WRITER_ABS_MAX_DEG_HIGH   = 210.0
WRITER_ABS_MAX_DEG = WRITER_ABS_MAX_DEG_NORMAL   # default / --max-angle ceiling


def _clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def _touch_enable(enable_file=ENABLE_FILE):
    """Best-effort create/refresh the enable ('session live') file."""
    try:
        open(enable_file, "a").close()
        os.utime(enable_file, None)
    except OSError as e:
        print(f"[writer] WARN could not touch {enable_file}: {e}")


def _remove_enable(enable_file=ENABLE_FILE):
    """Best-effort remove the enable ('session live') file.

    Returns True if a file was actually removed, False if none existed.
    """
    try:
        os.remove(enable_file)
        return True
    except FileNotFoundError:
        return False
    except OSError as e:
        print(f"[writer] WARN could not remove {enable_file}: {e}")
        return False


def atomic_write_target(path, angle_deg, active, high_range=False):
    """Atomically write {angle_deg, ts, active, high_range} with the DEVICE's own wall clock.

    temp + os.replace is atomic on POSIX, so the hook's json.load never sees a
    partially written file. ts is stamped here (device side) so the hook's
    freshness window is same-clock. `active` and `high_range` are passed through
    from the sender; high_range is never True when active=False (enforced here
    as belt-and-suspenders even if the caller already checked).
    """
    payload = {
        "angle_deg": round(float(angle_deg), 3),
        "ts": time.time(),          # DEVICE clock — matches the hook's time.time()
        "active": bool(active),
        "high_range": bool(active and high_range),  # never True when inactive
    }
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(payload, f)
    os.replace(tmp, path)


DEADMAN_S = 0.30   # no fresh datagram for this long -> dead-man: remove enable + inactive record


class _MeasReader:
    """Lazily subscribes to cereal `carState` and reports the latest MEASURED steering
    angle (deg), echoed back to the sender in the ACK so the joystick/sender UI can
    show it. Read-only, off the command path. Device-only: on a laptop (no cereal) or
    if carState is not publishing (car off), it degrades silently to None so imports,
    offline tests, and the command path are unaffected. Adds one `carState` msgq reader
    on the device (freed on reboot), same as the other read-only monitors."""
    def __init__(self):
        self._tried = False
        self._sock = None
        self._messaging = None
        self._clog = None
        self.meas = None

    def _ensure(self):
        if self._tried:
            return
        self._tried = True
        try:
            import cereal.messaging as messaging
            from cereal import log as clog
            self._messaging = messaging
            self._clog = clog
            self._sock = messaging.sub_sock("carState", timeout=0)
            print("[writer] carState reader up -> reporting MEASURED angle in ACKs")
        except Exception as e:
            print(f"[writer] no carState reader ({e}); MEASURED will be unavailable")
            self._sock = None

    def poll(self):
        """Non-blocking: refresh meas from the newest carState, return it (or None)."""
        self._ensure()
        if self._sock is None:
            return self.meas
        try:
            got = self._messaging.drain_sock_raw(self._sock, wait_for_one=False)
            if got:
                with self._clog.Event.from_bytes(got[-1]) as evt:
                    self.meas = round(float(evt.carState.steeringAngleDeg), 2)
        except Exception:
            pass
        return self.meas


def _parse_target(data, abs_max_deg):
    """Parse one datagram -> clamped (angle, active, high_range), or None if garbled.
    A bad packet never poisons the target file. high_range is force-False unless active."""
    try:
        obj = json.loads(data.decode("utf-8"))
        angle = float(obj["angle_deg"])
        active = bool(obj.get("active", False))
        high_range = bool(obj.get("high_range", False)) and active
    except (ValueError, KeyError, TypeError, UnicodeDecodeError):
        return None
    cap = WRITER_ABS_MAX_DEG_HIGH if high_range else abs_max_deg
    return (_clamp(angle, -cap, cap), active, high_range)


def _serve_udp(sock, target_file, abs_max_deg, verbose, meas_reader=None):
    """UDP 'latest-wins' receive loop (fix D). Each datagram is one complete target
    update; per wake we drain ALL queued datagrams and apply ONLY the newest valid
    one (dropping stale intermediates is lossless -- angles are absolute, so no
    backlog of old angles can ever replay). A tiny ACK is echoed to each sender so
    it can show link UP/DOWN. Dead-man: if no fresh datagram arrives within
    DEADMAN_S the session ends -- enable file removed + inactive record written --
    exactly as a TCP disconnect used to. The hook's STALE_S=0.20 guard is the
    real-time fail-safe underneath this (it stops overriding 200 ms after the last
    fresh target regardless of the enable file)."""
    session_live = False
    last_rx = 0.0
    n_written = 0
    while True:
        r, _, _ = select.select([sock], [], [], 0.05)
        latest = None
        peer = None
        if r:
            while True:                    # drain all queued datagrams -> keep the last valid
                try:
                    data, addr = sock.recvfrom(4096)
                except (BlockingIOError, InterruptedError):
                    break
                except OSError:
                    break
                peer = addr
                parsed = _parse_target(data, abs_max_deg)
                if parsed is not None:
                    latest = parsed
            if peer is not None:
                meas = meas_reader.poll() if meas_reader is not None else None
                try:
                    sock.sendto(json.dumps({"m": meas}).encode(), peer)  # ACK: liveness + MEASURED angle
                except OSError:
                    pass
        now = time.monotonic()
        if latest is not None:
            if not session_live:
                # Fresh session: remove-then-touch so a stale leftover enable file
                # can't be mistaken for this one (matches the old TCP-connect behavior).
                _remove_enable()
                _touch_enable()
                session_live = True
                print(f"[writer] session start ({peer[0]}:{peer[1]})" if peer else "[writer] session start")
            angle, active, high_range = latest
            try:
                atomic_write_target(target_file, angle, active, high_range)
                n_written += 1
                if verbose and (n_written % 50 == 0):
                    print(f"[writer] wrote {n_written} targets (last angle_deg={angle:+.2f})")
            except OSError as e:
                print(f"[writer] WARN could not write {target_file}: {e}")
            last_rx = now
        elif session_live and (now - last_rx) > DEADMAN_S:
            # Dead-man: sender stopped or link dropped -> end session, same as a TCP
            # disconnect. Remove enable immediately, then write an inactive record so
            # the next session's first hook frame can never read a stale high_range.
            _remove_enable()
            try:
                atomic_write_target(target_file, 0.0, False, False)
            except OSError:
                pass
            session_live = False
            print(f"[writer] dead-man: no datagram for {DEADMAN_S*1000:.0f} ms; enable "
                  f"removed, target reset inactive (wrote {n_written}). Hook already "
                  f"fell back within STALE_S.")


def run(host, port, target_file, abs_max_deg, verbose):
    # Startup: clear any stale enable file left over from a prior crashed/
    # killed run — a fresh process start must never inherit a "session live"
    # marker from before.
    if _remove_enable():
        print(f"[writer] startup: cleared stale enable file {ENABLE_FILE}")
    else:
        print(f"[writer] startup: no stale enable file found ({ENABLE_FILE})")

    # Best-effort cleanup on process exit, including non-KeyboardInterrupt
    # signals (SIGTERM) and normal interpreter exit (atexit) — a backstop
    # behind the try/finally below, not a replacement for it.
    atexit.register(_remove_enable)

    def _on_signal(signum, frame):
        _remove_enable()
        raise SystemExit(0)

    signal.signal(signal.SIGTERM, _on_signal)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((host, port))
    sock.setblocking(False)
    print(f"[writer] UDP listening on {host}:{port} -> {target_file}")
    print(f"[writer] clamp +/-{abs_max_deg:.0f} deg. Enable file {ENABLE_FILE} is "
          f"automated around datagram flow (touched on the first fresh datagram, "
          f"removed after {DEADMAN_S*1000:.0f} ms of silence = dead-man) — it means "
          f"ONLY 'a session is live', NOT 'actively overriding' (that also needs the "
          f"sender's override toggle, key M).")
    print("[writer] Ctrl+C to stop. (Run under `screen -S msteer` to survive SSH "
          "disconnect.)")
    try:
        # one latest-wins loop; UDP has no per-client accept. meas_reader echoes the
        # car's measured steering angle back in each ACK (read-only, off the command path).
        _serve_udp(sock, target_file, abs_max_deg, verbose, _MeasReader())
    except KeyboardInterrupt:
        print("\n[writer] stopped.")
    finally:
        _remove_enable()
        sock.close()


def main():
    p = argparse.ArgumentParser(description="Manual-steer target writer (device side)")
    p.add_argument("--host", default="0.0.0.0",
                   help="bind address (default 0.0.0.0 — reachable over WiFi/hotspot)")
    p.add_argument("--port", type=int, default=5557,
                   help="listen port (default 5557; 5555/5556 are the CAN/cereal servers)")
    p.add_argument("--out", default=TARGET_FILE,
                   help=f"target file path (default {TARGET_FILE})")
    p.add_argument("--max-angle", dest="max_angle", type=float, default=WRITER_ABS_MAX_DEG,
                   help=f"outermost clamp on received angle, deg (default {WRITER_ABS_MAX_DEG})")
    p.add_argument("--verbose", action="store_true", help="log every 50th write")
    args = p.parse_args()
    run(args.host, args.port, args.out, args.max_angle, args.verbose)


if __name__ == "__main__":
    main()
