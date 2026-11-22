#!/usr/bin/env python3
# manual_control.py — ONE laptop controller for BOTH manual STEERING and manual ACC (speed), with a
# combined pygame dashboard. Keyboard by default; --joystick for gamepad(s); --detect to find axes.
#
#   python3 manual_control.py --host 192.168.1.50                 # keyboard + dashboard
#   python3 manual_control.py --host 192.168.1.50 --joystick      # gamepad(s)
#   python3 manual_control.py --host 192.168.1.50 --detect        # list joysticks/axes/buttons
#
# Joystick mapping (per request): ACC = Y-axis of one stick, STEER = X-axis of another stick.
#   --acc-joy 0 --acc-axis 1   (ACC on joystick 0, Y-axis)      [up = accelerate, down = decel]
#   --steer-joy 1 --steer-axis 0  (STEER on joystick 1, X-axis) [right = +deg]
#   --acc-toggle / --steer-toggle : buttons that ARM each override. Run --detect to find indices.
#
# TWO device writers must be running (they land the values in /tmp for the carcontroller hooks):
#   manual_steer_writer.py  (UDP 5557)  ->  steering
#   acc_writer.py           (TCP 5558)  ->  ACC
# Each override starts OFF; connecting never arms anything. Dead-man: stop streaming -> files go
# stale -> hooks fall back. Both only reach the car while openpilot is engaged (lat_active).
# The real brake pedal overrides ACC at all times.
import argparse, json, socket, sys, time
from manual_steer_sender import TargetLink, clamp, ANGLE_CAP_NORMAL, ANGLE_CAP_HIGH, HARD_MAX_ANGLE_DEG

STEER_PORT = 5557
ACC_PORT   = 5558
ACC_INACTIVE = 100
ACC_FLOOR = 80          # physical -20 (device hook has the hard floor too)
ACC_CEIL  = 120         # physical +20
STEER_RATE = 4.0        # deg/frame for keyboard hold-to-steer (and auto-return)
HZ = 50.0


class AccLink:
    """TCP client to acc_writer.py (port 5558). Sends {accel_raw, override}, reads vEgo/aEgo ACK."""
    def __init__(self, host, port):
        self.up = False; self.buf = b""; self.vEgo = None; self.aEgo = None; self.link_t = 0.0
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.settimeout(3.0); self.sock.connect((host, port)); self.sock.setblocking(False)
            self.up = True
        except OSError:
            self.sock = None

    def send(self, accel_raw, override):
        if not self.up: return
        try:
            self.sock.sendall((json.dumps({"accel_raw": int(accel_raw), "override": bool(override)}) + "\n").encode())
        except OSError:
            self.up = False

    def poll(self):
        if not self.up: return
        try:
            d = self.sock.recv(4096)
            if d:
                self.buf += d
                while b"\n" in self.buf:
                    line, self.buf = self.buf.split(b"\n", 1)
                    try:
                        m = json.loads(line); self.vEgo = m.get("vEgo"); self.aEgo = m.get("aEgo"); self.link_t = time.time()
                    except Exception:
                        pass
        except (OSError, BlockingIOError):
            pass

    def link_ok(self):
        return self.up and (time.time() - self.link_t) < 0.6

    def close(self):
        try: self.sock.sendall((json.dumps({"accel_raw": ACC_INACTIVE, "override": False}) + "\n").encode())
        except Exception: pass
        try: self.sock.close()
        except Exception: pass


def acc_from_axis(axis_val, invert, deadzone):
    """Y-axis [-1..1] -> accel_raw. Up (negative on most pads) = accelerate; down = decel."""
    v = -axis_val if not invert else axis_val      # up(neg) -> positive command
    if abs(v) < deadzone: v = 0.0
    raw = ACC_INACTIVE + round(v * (ACC_CEIL - ACC_INACTIVE))
    return int(max(ACC_FLOOR, min(ACC_CEIL, raw)))


def steer_from_axis(axis_val, cap, invert, deadzone):
    v = axis_val if not invert else -axis_val
    if abs(v) < deadzone: v = 0.0
    return clamp(v * cap, -cap, cap)


# ───────────────────────── detect ─────────────────────────
def run_detect(args):
    import pygame
    pygame.init(); pygame.display.set_mode((520, 140)); pygame.display.set_caption("manual_control --detect")
    pygame.joystick.init()
    n = pygame.joystick.get_count()
    print("pygame %s, joystick count = %d" % (pygame.version.ver, n))
    js = []
    for i in range(n):
        j = pygame.joystick.Joystick(i); j.init(); js.append(j)
        print("  joy[%d] %r  axes=%d buttons=%d" % (i, j.get_name(), j.get_numaxes(), j.get_numbuttons()))
    print("move sticks / press buttons; Ctrl-C to stop")
    try:
        while True:
            pygame.event.pump()
            for i, j in enumerate(js):
                ax = [round(j.get_axis(k), 2) for k in range(j.get_numaxes())]
                bt = [k for k in range(j.get_numbuttons()) if j.get_button(k)]
                sys.stdout.write("\r joy[%d] axes=%s buttons=%s        " % (i, ax, bt))
            sys.stdout.flush(); time.sleep(0.05)
    except KeyboardInterrupt:
        print()


# ───────────────────────── dashboard ─────────────────────────
def draw(surf, fonts, st):
    f_hdr, f_big, f_mid, f_sm = fonts
    BG=(20,20,30); HEADER=(38,38,58); WHITE=(220,220,220); LABEL=(140,140,190)
    GREEN=(80,220,100); YELLOW=(240,200,50); RED=(230,70,70); BLUE=(90,160,240); GREY=(70,70,90)
    surf.fill(BG); W = surf.get_width()
    import pygame
    pygame.draw.rect(surf, HEADER, (0,0,W,28))
    surf.blit(f_hdr.render("Kommu.AI — BYD Dolphin  |  Manual STEER + ACC  (%s)" % st["mode"], True, WHITE), (10,5))

    def gauge(x,y,w,h,lo,hi,val,color,label,tick=None):
        pygame.draw.rect(surf,(35,35,50),(x,y,w,h))
        cx=x+int((0-lo)/(hi-lo)*w); pygame.draw.line(surf,(90,90,110),(cx,y),(cx,y+h),1)
        if val is not None:
            fr=max(0.0,min(1.0,(val-lo)/(hi-lo))); mx=x+int(fr*w)
            if val>=0: pygame.draw.rect(surf,color,(cx,y+3,mx-cx,h-6))
            else: pygame.draw.rect(surf,color,(mx,y+3,cx-mx,h-6))
            pygame.draw.line(surf,WHITE,(mx,y-2),(mx,y+h+2),2)
        if tick is not None:
            tf=max(0.0,min(1.0,(tick-lo)/(hi-lo))); tx=x+int(tf*w)
            pygame.draw.line(surf,(210,210,130),(tx,y-2),(tx,y+h+2),2)
        surf.blit(f_sm.render(label,True,LABEL),(x,y-17))

    # STEER panel (left)
    scol = GREEN if st["steer_ov"] else GREY
    surf.blit(f_mid.render("STEER", True, LABEL), (14,40))
    surf.blit(f_big.render("%+7.1f deg" % st["angle"], True, (BLUE if st["steer_ov"] else GREY)), (14,60))
    surf.blit(f_mid.render("override "+("ON "+("HIGH" if st["high"] else "NORM") if st["steer_ov"] else "off"),
                           True, (YELLOW if st["steer_ov"] else GREY)), (14,98))
    gauge(14,138,400,22,-st["cap"],st["cap"],st["angle"],(BLUE if st["steer_ov"] else GREY),"commanded angle (deg)")
    mtxt = "--" if st["measured"] is None else "%+.1f deg" % st["measured"]
    surf.blit(f_sm.render("measured: %s   link %s"%(mtxt,"UP" if st["steer_link"] else "down"),
                          True, GREEN if st["steer_link"] else RED),(14,166))

    # ACC panel (right)
    x0=440
    emit=st["acc_emit"]; ph=emit-100
    acol = GREEN if emit==100 else (BLUE if emit>100 else YELLOW)
    if abs(ph)>=18: acol=RED
    surf.blit(f_mid.render("ACC", True, LABEL), (x0,40))
    surf.blit(f_big.render("raw %3d (%+d)" % (emit,ph), True, acol), (x0,60))
    surf.blit(f_mid.render("override "+("ON" if st["acc_ov"] else "off")+("" if st["acc_ov"] else "  [dial held]"),
                           True,(YELLOW if st["acc_ov"] else GREY)),(x0,98))
    gauge(x0,138,W-x0-14,22,-20,20,ph,acol,"commanded accel (raw units)",tick=st["acc_target"]-100)
    atxt="--" if st["aEgo"] is None else "%+.2f m/s2"%st["aEgo"]
    vtxt="--" if st["vEgo"] is None else "%.0f km/h"%(st["vEgo"]*3.6)
    surf.blit(f_sm.render("aEgo: %s   vEgo: %s   link %s"%(atxt,vtxt,"UP" if st["acc_link"] else "down"),
                          True,GREEN if st["acc_link"] else RED),(x0,166))

    surf.blit(f_sm.render(st["keys"], True, LABEL), (14, surf.get_height()-22))


def run(args):
    import pygame
    joy = bool(args.joystick)
    steer = TargetLink(args.host, args.steer_port)
    acc = AccLink(args.host, args.acc_port)

    pygame.init()
    W,H = 900, 220
    pygame.display.set_mode((W,H)); pygame.display.set_caption("Kommu.AI — Manual STEER + ACC")
    clock = pygame.time.Clock()
    try:
        fonts = (pygame.font.SysFont("monospace",17,bold=True), pygame.font.SysFont("monospace",26,bold=True),
                 pygame.font.SysFont("monospace",18), pygame.font.SysFont("monospace",13))
    except Exception:
        fonts = tuple(pygame.font.Font(None,22) for _ in range(4))

    js_steer = js_acc = None
    if joy:
        pygame.joystick.init()
        if pygame.joystick.get_count() == 0:
            sys.exit("[joystick] no controller. Plug in and run --detect.")
        def getj(i):
            if i >= pygame.joystick.get_count(): sys.exit("[joystick] joy index %d not present (run --detect)"%i)
            j = pygame.joystick.Joystick(i); j.init(); return j
        js_acc = getj(args.acc_joy); js_steer = getj(args.steer_joy)

    angle = 0.0; steer_ov = False; high = False
    acc_target = ACC_INACTIVE; acc_ov = False
    hold_l = hold_r = False
    prev_sbtn = prev_abtn = False
    keys_help = ("keyboard: a/d or </>=steer   w/s or up/down=accel/decel   m=steerOvr  h=high  o=accOvr  space=0  q=quit"
                 if not joy else
                 "joystick: ACC=joy%d Y  STEER=joy%d X  | acc-tog btn[%s] steer-tog btn[%s] | q/window=quit"
                 % (args.acc_joy, args.steer_joy, args.acc_toggle, args.steer_toggle))

    running = True
    while running:
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT: running = False
            elif ev.type == pygame.KEYDOWN:
                if ev.key in (pygame.K_q, pygame.K_ESCAPE): running = False
                elif ev.key == pygame.K_m: steer_ov = not steer_ov;  high = high and steer_ov
                elif ev.key == pygame.K_h and steer_ov: high = not high
                elif ev.key == pygame.K_o: acc_ov = not acc_ov
                elif ev.key == pygame.K_SPACE: acc_target = ACC_INACTIVE
                elif not joy and ev.key in (pygame.K_LEFT, pygame.K_a): hold_l = True
                elif not joy and ev.key in (pygame.K_RIGHT, pygame.K_d): hold_r = True
                elif not joy and ev.key in (pygame.K_w, pygame.K_UP): acc_target = min(ACC_CEIL, acc_target + 1)
                elif not joy and ev.key in (pygame.K_s, pygame.K_DOWN): acc_target = max(ACC_FLOOR, acc_target - 1)
            elif ev.type == pygame.KEYUP:
                if ev.key in (pygame.K_LEFT, pygame.K_a): hold_l = False
                elif ev.key in (pygame.K_RIGHT, pygame.K_d): hold_r = False

        cap = ANGLE_CAP_HIGH if (steer_ov and high) else args.max_angle

        if joy:
            # toggle buttons (edge-detected)
            sb = bool(js_steer.get_button(args.steer_toggle)) if args.steer_toggle < js_steer.get_numbuttons() else False
            ab = bool(js_acc.get_button(args.acc_toggle)) if args.acc_toggle < js_acc.get_numbuttons() else False
            if sb and not prev_sbtn: steer_ov = not steer_ov
            if ab and not prev_abtn: acc_ov = not acc_ov
            prev_sbtn, prev_abtn = sb, ab
            angle = steer_from_axis(js_steer.get_axis(args.steer_axis), cap, args.steer_invert, args.deadzone)
            acc_target = acc_from_axis(js_acc.get_axis(args.acc_axis), args.acc_invert, args.deadzone)
        else:
            # keyboard hold-to-steer with auto-return to centre
            if hold_l and not hold_r: angle = clamp(angle - STEER_RATE, -cap, cap)
            elif hold_r and not hold_l: angle = clamp(angle + STEER_RATE, -cap, cap)
            else:
                if angle > 0: angle = max(0.0, angle - STEER_RATE)
                elif angle < 0: angle = min(0.0, angle + STEER_RATE)
            angle = clamp(angle, -cap, cap)

        # stream both
        steer_link = steer.send_angle(angle, steer_ov, high)   # returns link-up; refreshes meas_angle
        acc_emit = acc_target if acc_ov else ACC_INACTIVE
        acc.send(acc_emit, acc_ov)
        acc.poll()
        measured = steer.meas_angle

        st = dict(mode=("JOYSTICK" if joy else "KEYBOARD"),
                  angle=angle, steer_ov=steer_ov, high=high, cap=cap, measured=measured,
                  steer_link=steer_link,
                  acc_emit=acc_emit, acc_target=acc_target, acc_ov=acc_ov,
                  aEgo=acc.aEgo, vEgo=acc.vEgo, acc_link=acc.link_ok(), keys=keys_help)
        draw(pygame.display.get_surface(), fonts, st)
        pygame.display.flip(); clock.tick(HZ)

    steer.send_angle(0.0, False, False); steer.close()
    acc.close(); pygame.quit()
    print("closed (steer inactive + acc inactive sent; links dropped = dead-man).")


def main():
    p = argparse.ArgumentParser(description="Combined manual steering + ACC controller")
    p.add_argument("--host", required=True)
    p.add_argument("--steer-port", type=int, default=STEER_PORT)
    p.add_argument("--acc-port", type=int, default=ACC_PORT)
    p.add_argument("--max-angle", type=float, default=ANGLE_CAP_NORMAL)
    p.add_argument("--joystick", action="store_true", help="use gamepad(s) instead of keyboard")
    p.add_argument("--detect", action="store_true", help="list joysticks / live axes+buttons, then exit")
    p.add_argument("--acc-joy", type=int, default=0, help="ACC joystick index (default 0)")
    p.add_argument("--acc-axis", type=int, default=1, help="ACC axis (Y, default 1)")
    p.add_argument("--acc-toggle", type=int, default=5, help="ACC override button (default 5)")
    p.add_argument("--acc-invert", action="store_true")
    p.add_argument("--steer-joy", type=int, default=1, help="STEER joystick index (default 1)")
    p.add_argument("--steer-axis", type=int, default=0, help="STEER axis (X, default 0)")
    p.add_argument("--steer-toggle", type=int, default=5, help="STEER override button (default 5)")
    p.add_argument("--steer-invert", action="store_true")
    p.add_argument("--deadzone", type=float, default=0.08)
    args = p.parse_args()
    if args.detect: run_detect(args)
    else: run(args)


if __name__ == "__main__":
    main()
