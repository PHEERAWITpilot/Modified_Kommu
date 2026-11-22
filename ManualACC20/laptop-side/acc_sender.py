#!/usr/bin/env python3
# acc_sender.py (laptop side) — pygame dashboard for the ACC_CMD injection / ESC-obedience test.
# Same transport + safety model as acc_sender.py (TCP -> acc_writer.py, {accel_raw, override} @50 Hz,
# dead-man = stop streaming), but with a visual HUD like the manual-steering sender, showing the
# commanded accel AND the car's actual aEgo so you can see command vs response while calibrating.
#
#   python3 acc_sender.py --host 192.168.1.50
#
# SAFETY: starts INACTIVE (raw 100 = 0) and OVERRIDE OFF (writer forces inactive until 'o'). The hook
# only reaches the ESC while openpilot is engaged (lat_active), and clamps raw to [90,110]=[-10,+10].
# The real brake pedal overrides the ESC at all times. Keep a foot over it.
#
# KEYS:  o = OVERRIDE on/off   s/down = decel -1 (to -10)   w/up = accel +1 (to +10)
#        space = INACTIVE(0)   q/ESC = quit (dead-man)
import argparse, json, socket, time

INACTIVE_RAW = 100
UI_FLOOR = 80          # UI governor (physical -20). Device hook floor is the hard limit.
UI_CEIL = 120          # UI governor (physical +20).
HZ = 50.0

def main():
    p = argparse.ArgumentParser(description="ACC_CMD injection sender (pygame HUD)")
    p.add_argument("--host", required=True)
    p.add_argument("--port", type=int, default=5558)
    p.add_argument("--floor", type=int, default=UI_FLOOR)
    p.add_argument("--ceil", type=int, default=UI_CEIL)
    args = p.parse_args()

    try:
        import pygame
    except ImportError:
        print("[error] pygame not installed. Run: pip install pygame"); return

    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.settimeout(4.0); sock.connect((args.host, args.port)); sock.setblocking(False)

    pygame.init()
    W, H = 860, 320
    pygame.display.set_mode((W, H))
    pygame.display.set_caption("Kommu.AI — BYD Dolphin  ACC_CMD Injection Sender")
    clock = pygame.time.Clock()
    try:
        f_hdr = pygame.font.SysFont("monospace", 18, bold=True)
        f_big = pygame.font.SysFont("monospace", 30, bold=True)
        f_mid = pygame.font.SysFont("monospace", 20)
        f_sm = pygame.font.SysFont("monospace", 14)
    except Exception:
        f_hdr = f_big = f_mid = f_sm = pygame.font.Font(None, 22)

    BG=(20,20,30); HEADER=(38,38,58); WHITE=(220,220,220); LABEL=(140,140,190)
    GREEN=(80,220,100); YELLOW=(240,200,50); RED=(230,70,70); BLUE=(90,160,240); GREY=(70,70,90)

    target_raw = INACTIVE_RAW
    override = False
    vEgo = aEgo = None
    link_t = 0.0
    buf = b""

    def gauge(surf, x, y, w, h, lo, hi, val, color, label, unit):
        pygame.draw.rect(surf, (35,35,50), (x, y, w, h))
        cx = x + int((0 - lo) / (hi - lo) * w)            # zero position
        pygame.draw.line(surf, (90,90,110), (cx, y), (cx, y+h), 1)
        if val is not None:
            frac = max(0.0, min(1.0, (val - lo) / (hi - lo)))
            mx = x + int(frac * w)
            if val >= 0:
                pygame.draw.rect(surf, color, (cx, y+3, mx-cx, h-6))
            else:
                pygame.draw.rect(surf, color, (mx, y+3, cx-mx, h-6))
            pygame.draw.line(surf, WHITE, (mx, y-2), (mx, y+h+2), 2)
        surf.blit(f_sm.render("%s  [%g .. %g %s]" % (label, lo, hi, unit), True, LABEL), (x, y-18))

    running = True
    while running:
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                running = False
            elif ev.type == pygame.KEYDOWN:
                if ev.key in (pygame.K_q, pygame.K_ESCAPE):
                    running = False
                elif ev.key == pygame.K_o:
                    override = not override
                elif ev.key in (pygame.K_s, pygame.K_DOWN):
                    target_raw = max(args.floor, target_raw - 1)
                elif ev.key in (pygame.K_w, pygame.K_UP):
                    target_raw = min(args.ceil, target_raw + 1)
                elif ev.key == pygame.K_SPACE:
                    target_raw = INACTIVE_RAW

        # --- stream + recv ACK ---
        emit = target_raw if override else INACTIVE_RAW
        try:
            sock.sendall((json.dumps({"accel_raw": emit, "override": override}) + "\n").encode())
        except OSError:
            running = False
        try:
            data = sock.recv(4096)
            if data:
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    try:
                        m = json.loads(line); vEgo = m.get("vEgo"); aEgo = m.get("aEgo"); link_t = time.time()
                    except Exception:
                        pass
        except (OSError, BlockingIOError):
            pass

        # --- render ---
        surf = pygame.display.get_surface(); surf.fill(BG)
        pygame.draw.rect(surf, HEADER, (0,0,W,28))
        surf.blit(f_hdr.render("Kommu.AI — BYD Dolphin  |  ACC_CMD Injection (ESC-obedience test)", True, WHITE), (10,5))

        cmd_phys = emit - 100
        ccol = GREEN if emit == 100 else (BLUE if emit > 100 else YELLOW)
        if abs(cmd_phys) >= 18: ccol = RED
        surf.blit(f_mid.render("COMMANDING", True, LABEL), (14, 44))
        surf.blit(f_big.render("raw %3d   (%+d)" % (emit, cmd_phys), True, ccol), (14, 64))

        if override:
            surf.blit(f_big.render("⚠ OVERRIDE ON", True, RED if emit!=100 else YELLOW), (430, 60))
        else:
            surf.blit(f_big.render("OVERRIDE off", True, GREY), (430, 60))

        # DESIRED = what you dialed (target_raw); distinct from COMMANDING (inactive until OVERRIDE on)
        tphys = target_raw - 100
        tcol = GREEN if target_raw == 100 else (BLUE if target_raw > 100 else YELLOW)
        if abs(tphys) >= 18: tcol = RED
        hold = "" if override else "   [held - press o to apply]"
        surf.blit(f_mid.render("DESIRED (dial): raw %3d  (%+d)%s" % (target_raw, tphys, hold), True, tcol), (14, 104))

        gauge(surf, 14, 150, 832, 26, -20, 20, cmd_phys, ccol, "COMMANDED accel (raw units)", "")
        # tick showing the DESIRED dial position on the same gauge (even when commanding inactive)
        _tf = max(0.0, min(1.0, (tphys - (-20)) / 40.0))
        _tx = 14 + int(_tf * 832)
        pygame.draw.line(surf, (210,210,130), (_tx, 148), (_tx, 178), 2)
        gauge(surf, 14, 210, 832, 26, -4, 4, aEgo, (120,220,160), "MEASURED aEgo (car response)", "m/s2")

        vtxt = "--" if vEgo is None else "%.2f m/s (%.0f km/h)" % (vEgo, vEgo*3.6)
        atxt = "--" if aEgo is None else "%+.2f m/s2" % aEgo
        surf.blit(f_mid.render("vEgo: %s     aEgo: %s" % (vtxt, atxt), True, WHITE), (14, 248))

        link_ok = (time.time() - link_t) < 0.5
        surf.blit(f_sm.render("LINK: %s" % ("UP" if link_ok else "stale/down"), True, GREEN if link_ok else RED), (720, 248))
        surf.blit(f_sm.render("o=OVERRIDE   s/down=decel -1   w/up=accel +1   space=INACTIVE   q=quit(dead-man)",
                              True, LABEL), (14, 292))

        pygame.display.flip()
        clock.tick(HZ)

    # dead-man: inactive + drop link
    try: sock.sendall((json.dumps({"accel_raw": INACTIVE_RAW, "override": False}) + "\n").encode())
    except OSError: pass
    sock.close(); pygame.quit()
    print("closed (inactive sent, link dropped = dead-man).")

if __name__ == "__main__":
    main()
