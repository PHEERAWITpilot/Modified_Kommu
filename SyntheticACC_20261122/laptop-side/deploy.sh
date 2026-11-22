#!/usr/bin/env bash
# deploy.sh -- deploy / rollback / verify the BYD synthetic-ACC patch set.
#
#   ./deploy.sh <device-ip> deploy     # backup + push synth_acc.py, carstate.py, carcontroller.py; md5-verify
#   ./deploy.sh <device-ip> rollback   # restore stock carstate + carcontroller, remove synth_acc.py, disarm
#   ./deploy.sh <device-ip> verify     # check deployed md5s + card running + live canValid/available/enabled
#
# card is only_onroad and is (re)started at boot, so after deploy you must REBOOT (or ignition cycle)
# for the new code to load. Arm/disarm with synthctl.sh (persistent, read at card start).
set -u
IP="${1:?usage: deploy.sh <device-ip> deploy|rollback|verify}"
CMD="${2:?usage: deploy.sh <device-ip> deploy|rollback|verify}"
KEY=~/.ssh/id_ed25519
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BYD=/data/openpilot/opendbc_repo/opendbc/car/byd
declare -A DST=(
  [synth_acc.py]="$BYD/synth_acc.py"
  [carstate.py]="$BYD/cam_lka/carstate.py"
  [carcontroller.py]="$BYD/cam_lka/carcontroller.py"
)
rsh() { ssh -i "$KEY" -o ConnectTimeout=12 "kommu@$IP" "$1"; }
md5l() { md5sum "$1" | cut -d" " -f1; }
md5r() { rsh "md5sum $1 2>/dev/null | cut -d' ' -f1"; }

deploy() {
  local ts; ts=$(date +%Y%m%d-%H%M%S); local ok=1
  for f in carstate.py carcontroller.py synth_acc.py; do
    local d="${DST[$f]}"
    rsh "[ -f $d ] && cp -n $d ${d}.bak_${ts}_\$(md5sum $d|cut -c1-8) || true"   # backup if present
    scp -i "$KEY" -o ConnectTimeout=12 "$HERE/$f" "kommu@$IP:$d" >/dev/null || { echo "scp FAILED: $f"; ok=0; continue; }
    local l r; l=$(md5l "$HERE/$f"); r=$(md5r "$d")
    if [ "$l" = "$r" ]; then echo "ok   $f -> $d  (md5 ${l:0:8})"; else echo "MD5 MISMATCH $f: local ${l:0:8} != device ${r:0:8}"; ok=0; fi
  done
  [ $ok = 1 ] && echo ">> deployed. REBOOT (or ignition cycle) to load. Then: synthctl.sh $IP arm; deploy.sh $IP verify" \
             || echo ">> deploy had errors -- do NOT reboot until resolved."
}

rollback() {
  local ts; ts=$(date +%Y%m%d-%H%M%S)
  for f in carstate.py carcontroller.py; do
    rsh "cp -n ${DST[$f]} ${DST[$f]}.prerollback_${ts} || true"
    scp -i "$KEY" -o ConnectTimeout=12 "$HERE/${f%.py}.stock.py" "kommu@$IP:${DST[$f]}" >/dev/null \
      && echo "restored stock $f (md5 $(md5r "${DST[$f]}" | cut -c1-8))" || echo "restore FAILED: $f"
  done
  rsh "rm -f ${DST[synth_acc.py]} && printf '{\"armed\": false}\n' > /data/kommu_synth_acc.json"
  echo "removed synth_acc.py + disarmed. REBOOT to return fully to stock."
}

verify() {
  echo "=== deployed md5 (expect local) ==="
  for f in carstate.py carcontroller.py synth_acc.py; do
    printf "  %-18s device %s  local %s\n" "$f" "$(md5r "${DST[$f]}" | cut -c1-8)" "$(md5l "$HERE/$f" | cut -c1-8)"
  done
  echo "=== config / card ==="; rsh "cat /data/kommu_synth_acc.json 2>/dev/null; pgrep -f selfdrive.car.card >/dev/null && echo 'card: RUNNING' || echo 'card: NOT running'"
  echo "=== live belief-state (pre-engage: expect canValid=1 available=1 enabled=0 when armed) ==="
  rsh "env PYTHONPATH=/data/openpilot /usr/local/venv/bin/python3 - <<'PY'
import cereal.messaging as m, time
sm=m.SubMaster(['carState','selfdriveState','carControl']); t0=time.time(); last=None
while time.time()-t0<3:
    sm.update(50)
    try:
        r=(int(sm['carState'].canValid),int(sm['carState'].cruiseState.available),
           int(sm['carState'].cruiseState.enabled),int(sm['selfdriveState'].enabled),
           int(sm['carControl'].latActive))
        if r!=last: print('canValid=%d available=%d enabled=%d sdEnabled=%d latActive=%d'%r); last=r
    except Exception: pass
    time.sleep(0.05)
PY"
}

case "$CMD" in
  deploy) deploy ;;
  rollback) rollback ;;
  verify) verify ;;
  *) echo "unknown command: $CMD (deploy|rollback|verify)"; exit 2 ;;
esac
