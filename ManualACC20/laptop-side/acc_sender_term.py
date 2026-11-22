#!/usr/bin/env python3
# acc_sender.py (laptop side) — human control for the ACC_CMD injection / ESC-obedience test.
#
#   python3 acc_sender.py --host 192.168.1.50
#
# Terminal, step-based (NOT hold-to-press): you nudge the commanded deceleration one notch at a time
# and watch the car's actual aEgo respond. Streams {accel_raw, override} at 50 Hz over TCP to
# acc_writer.py on the device; stopping the stream (q / Ctrl-C / window close) is the dead-man.
#
# SAFETY MODEL
#   * Starts at INACTIVE (raw 100 = physical 0) and OVERRIDE OFF. With OVERRIDE OFF the writer forces
#     inactive no matter what is shown, so a connected session is a no-op until you press 'o'.
#   * UI floor clamps how far you can step toward braking (UI_FLOOR). The device hook has its OWN hard
#     floor (ACC_RAW_FLOOR) that this cannot exceed — two independent governors.
#   * The real brake pedal overrides the ESC at all times. Keep a foot over it.
#   * It only reaches the wheel/ESC while openpilot is actually engaged (the hook checks lat_active).
#
# KEYS
#   o        toggle OVERRIDE (off -> on). Off = inactive no matter what.
#   s / down step one notch toward BRAKE / decel      (accel_raw -1, floor 90 = -10)
#   w / up   step one notch toward ACCELERATE / release (accel_raw +1, ceil 110 = +10)
#   space    snap back to INACTIVE (raw 100)
#   q / ESC  quit (sends inactive, drops the link -> dead-man)
import argparse, json, os, socket, sys, termios, tty, select, time

INACTIVE_RAW = 100
UI_FLOOR = 80          # UI governor (physical -20). Device hook floor is the hard limit.
UI_CEIL = 120          # UI governor (physical +20).
HZ = 50.0

def main():
    p = argparse.ArgumentParser(description="ACC_CMD injection sender (step-based)")
    p.add_argument("--host", required=True)
    p.add_argument("--port", type=int, default=5558)
    p.add_argument("--floor", type=int, default=UI_FLOOR, help="UI min accel_raw (default 90 = -10)")
    args = p.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.settimeout(4.0); sock.connect((args.host, args.port)); sock.setblocking(False)
    print("connected to %s:%d" % (args.host, args.port))

    target_raw = INACTIVE_RAW
    override = False
    ego = (None, None)
    buf = b""

    fd = sys.stdin.fileno(); old = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    try:
        nxt = time.time()
        while True:
            # --- read keys (non-blocking); parse ESC/arrow sequences so arrows don't quit ---
            if select.select([sys.stdin], [], [], 0)[0]:
                data = os.read(sys.stdin.fileno(), 64).decode(errors="ignore")
                j = 0
                while j < len(data):
                    ch = data[j]; j += 1
                    if ch == "\x1b":                       # ESC: arrow = "\x1b[A/B", bare ESC = quit
                        if j < len(data) and data[j] == "[":
                            j += 1
                            arrow = data[j] if j < len(data) else ""; j += 1
                            if arrow == "A":   target_raw = min(UI_CEIL, target_raw + 1)  # up = release
                            elif arrow == "B": target_raw = max(args.floor, target_raw - 1)    # down = brake
                        else:
                            raise KeyboardInterrupt
                    elif ch == "q":
                        raise KeyboardInterrupt
                    elif ch == "o":
                        override = not override
                    elif ch == "s":
                        target_raw = max(args.floor, target_raw - 1)
                    elif ch == "w":
                        target_raw = min(UI_CEIL, target_raw + 1)
                    elif ch == " ":
                        target_raw = INACTIVE_RAW
            # --- stream at 50 Hz ---
            now = time.time()
            if now >= nxt:
                nxt = now + 1.0 / HZ
                emit = target_raw if override else INACTIVE_RAW
                try:
                    sock.sendall((json.dumps({"accel_raw": emit, "override": override}) + "\n").encode())
                except OSError:
                    print("\nlink lost"); break
                try:
                    data = sock.recv(4096)
                    if data:
                        buf += data
                        while b"\n" in buf:
                            line, buf = buf.split(b"\n", 1)
                            try:
                                m = json.loads(line); ego = (m.get("vEgo"), m.get("aEgo"))
                            except Exception:
                                pass
                except (OSError, BlockingIOError):
                    pass
                ov = "ON " if override else "off"
                emit_phys = emit - 100
                sys.stdout.write("\rOVERRIDE %s | target raw=%3d (%+d) | commanding raw=%3d (%+d) | vEgo=%s aEgo=%s   "
                                 % (ov, target_raw, target_raw - 100, emit, emit_phys, ego[0], ego[1]))
                sys.stdout.flush()
            time.sleep(0.002)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        try:
            sock.sendall((json.dumps({"accel_raw": INACTIVE_RAW, "override": False}) + "\n").encode())
        except OSError:
            pass
        sock.close()
        print("\nclosed (inactive sent, link dropped = dead-man).")

if __name__ == "__main__":
    main()
