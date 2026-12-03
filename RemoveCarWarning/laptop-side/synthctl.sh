#!/usr/bin/env bash
# synthctl.sh -- arm / disarm / status the BYD synthetic-ACC (ICC-button lateral engage).
#
#   ./synthctl.sh <device-ip> arm     [min_speed_ms]   # default 0.5
#   ./synthctl.sh <device-ip> disarm
#   ./synthctl.sh <device-ip> status
#
# Arming is a persistent JSON config at /data/kommu_synth_acc.json (survives reboot). It only takes
# effect with the synth_acc patch deployed (see deploy.sh) AND after the next card start (reboot /
# ignition cycle), because the canValid fix is read once at card start.
#
# SAFETY: armed => openpilot can engage LATERAL steering via the ICC button with the radar/ACC
# module disconnected and NO stock longitudinal. Keep it DISARMED unless you are actively testing.
set -u
IP="${1:?usage: synthctl.sh <device-ip> arm|disarm|status [min_speed_ms]}"
CMD="${2:?usage: synthctl.sh <device-ip> arm|disarm|status [min_speed_ms]}"
SPD="${3:-0.5}"
KEY=~/.ssh/id_ed25519
CFG=/data/kommu_synth_acc.json
rsh() { ssh -i "$KEY" -o ConnectTimeout=10 "kommu@$IP" "$1"; }

case "$CMD" in
  arm)
    rsh "printf '{\"armed\": true, \"engage_min_speed_ms\": %s}\n' '$SPD' > $CFG && touch /data/kommu_radar_keepalive && echo ARMED && cat $CFG"
    echo ">> radar keepalive ENABLED (dash warning cleared; gated by synth-armed, excludes 0x32E)."
    echo ">> reboot (or ignition cycle) for the canValid fix to take effect at card start."
    echo ">> SAFETY: lateral-only, no stock longitudinal. Disarm when done."
    ;;
  disarm)
    rsh "printf '{\"armed\": false}\n' > $CFG && rm -f /data/kommu_radar_keepalive && echo DISARMED && cat $CFG"
    echo ">> radar keepalive DISABLED. Takes effect within ~0.5 s live (latch clears); canValid stays relaxed until next card start."
    ;;
  status)
    echo "=== config ==="; rsh "cat $CFG 2>/dev/null || echo '(no config -> disarmed)'"
    echo "=== radar keepalive ==="; rsh "[ -e /data/kommu_radar_keepalive ] && echo 'ENABLED' || echo 'disabled'"
    echo "=== card running? ==="; rsh "pgrep -a -f 'selfdrive.car.card' | grep -v pgrep || echo 'card NOT running'"
    ;;
  *) echo "unknown command: $CMD (arm|disarm|status)"; exit 2 ;;
esac
