#!/usr/bin/env python3
# acc_writer.py (device side) — dumb TCP -> file writer for the ACC_CMD injection test.
#
#   env PYTHONPATH=/data/openpilot /usr/local/venv/bin/python3 acc_writer.py   # listens 0.0.0.0:5558
#
# Receives newline-delimited JSON {"accel_raw": <int>, "override": <bool>} from acc_sender.py (laptop),
# stamps its OWN ts, and writes /tmp/acc_cmd.json for acc_inject_hook.py to read. It manages the enable
# file around the session: touch on connect, REMOVE on disconnect/exit (so the hook stops instantly).
# It never encodes CAN. It is the device half of the dead-man: no live sender -> no fresh file -> the
# hook (which also checks staleness) stops emitting -> ESC reverts.
#
# When override is false it writes INACTIVE (raw 100) regardless of accel_raw, so a connected-but-idle
# session commands zero accel. ACKs back vEgo/aEgo (if cereal is up) so the sender can show the car's
# actual response for calibration.
import argparse, json, os, select, signal, socket, time

TARGET_FILE = "/tmp/acc_cmd.json"
ENABLE_FILE = "/tmp/ACC_INJECT_ENABLE"
INACTIVE_RAW = 100

def write_target(accel_raw):
    tmp = TARGET_FILE + ".tmp"
    with open(tmp, "w") as f:
        json.dump({"accel_raw": int(accel_raw), "ts": time.time()}, f)
    os.replace(tmp, TARGET_FILE)

def cleanup():
    try: os.remove(ENABLE_FILE)
    except OSError: pass
    try: write_target(INACTIVE_RAW)   # last write is inactive, then it goes stale
    except Exception: pass

def get_ego(sm):
    if sm is None: return None
    try:
        sm.update(0)
        return (round(float(sm["carState"].vEgo), 2), round(float(sm["carState"].aEgo), 2))
    except Exception:
        return None

def main():
    p = argparse.ArgumentParser(description="ACC_CMD injection target writer (device side)")
    p.add_argument("--port", type=int, default=5558)
    args = p.parse_args()

    sm = None
    try:
        import cereal.messaging as messaging
        sm = messaging.SubMaster(["carState"])
    except Exception:
        pass

    signal.signal(signal.SIGTERM, lambda *a: (cleanup(), os._exit(0)))
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", args.port)); srv.listen(1)
    print("acc_writer listening on 0.0.0.0:%d  (Ctrl-C to stop)" % args.port)
    try:
        while True:
            conn, addr = srv.accept()
            print("connected:", addr, "-> enable ON")
            open(ENABLE_FILE, "w").close()
            buf = b""
            try:
                while True:
                    r, _, _ = select.select([conn], [], [], 0.5)
                    if not r:
                        continue
                    chunk = conn.recv(4096)
                    if not chunk:
                        break
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        if not line.strip():
                            continue
                        try:
                            msg = json.loads(line)
                            raw = int(msg.get("accel_raw", INACTIVE_RAW)) if msg.get("override") else INACTIVE_RAW
                        except Exception:
                            raw = INACTIVE_RAW
                        write_target(raw)
                        ego = get_ego(sm)
                        if ego is not None:
                            try: conn.sendall((json.dumps({"vEgo": ego[0], "aEgo": ego[1]}) + "\n").encode())
                            except OSError: break
            finally:
                conn.close(); cleanup(); print("disconnected -> enable OFF, inactive written")
    except KeyboardInterrupt:
        pass
    finally:
        cleanup(); srv.close()

if __name__ == "__main__":
    main()
