#!/usr/bin/env bash
# Read-only check before running scripts/install_rover_control_center.sh with
# --rover-id on a rover computer: is the rover in a state where that is safe
# and will it do what is meant. Changes nothing, starts nothing, arms nothing:
# it reads git state, files, systemd state, one HTTP GET of the rover's own
# page and two read-only MQTT subscriptions inside the broker container.
# Runbook: openspec/changes/archive/2026-12-19-add-multi-rover-control-center/runbook-arcanine.md
#
# Usage:
#   scripts/rover_cc_preflight.sh HOST      # over ssh (e.g. jetson = the Xavier)
#   scripts/rover_cc_preflight.sh --local   # on this machine (a self-test of the check itself)
#
# Environment: ROVER_REPO (the rover's checkout, default ~/workspace/ackermann_rover_humble).
#
# Exit code: 0 READY, 1 NOT READY (the reasons are printed), 2 not reached or
# no answer (inconclusive: nothing was checked). The Xavier's ssh goes through
# Tailscale SSH in check mode; every ~12 h it asks for a browser approval, and
# this script then prints the address and exits 2.
set -uo pipefail

TARGET="${1:-}"
case "${TARGET}" in
    ""|-h|--help) sed -n '2,/^set /{ /^#/s/^# \?//p }' "$0"; exit 0 ;;
esac

# What runs on the rover: key=value lines, nothing else is printed. No command here
# writes anything.
remote_body() {
    cat <<'REMOTE'
set +e
REPO="${ROVER_REPO:-$HOME/workspace/ackermann_rover_humble}"
CFG=/etc/rover-control-center
SELF=rover-control-center-mosquitto-1
echo "host=$(hostname)"
echo "uptime=$(uptime -p 2>/dev/null)"
echo "branch=$(git -C "$REPO" rev-parse --abbrev-ref HEAD 2>/dev/null)"
echo "commit=$(git -C "$REPO" rev-parse --short HEAD 2>/dev/null)"
echo "dirty_files=$(git -C "$REPO" status --porcelain --untracked-files=no -- scripts/install_rover_control_center.sh scripts/systemd control_center 2>/dev/null | wc -l)"
echo "installer_has_rover_id=$(grep -c -e '--rover-id' "$REPO/scripts/install_rover_control_center.sh" 2>/dev/null)"
echo "cc_unit=$(systemctl is-enabled rover-control-center.service 2>/dev/null) $(systemctl is-active rover-control-center.service 2>/dev/null)"
echo "rover_units_broker=$(sed -n 's/^ROVER_BROKER_HOST=//p' /etc/default/rover-stack 2>/dev/null | head -n 1)"
echo "mirror_address=$(sed -n 's/^address //p' "$CFG/mosquitto.conf" 2>/dev/null | head -n 1)"
CID="$(sed -n 's/^remote_clientid //p' "$CFG/mosquitto.conf" 2>/dev/null | head -n 1)"
echo "mirror_client_id=$CID"
echo "mirror_rover_id=$(sed -n 's/^# rover id: //p' "$CFG/mosquitto.conf" 2>/dev/null | head -n 1)"
echo "mirror_topic_lines=$(grep -c '^topic ' "$CFG/mosquitto.conf" 2>/dev/null)"
echo "page_hosts=$(sed -n 's/^  hosts: //p' "$CFG/control_center.yaml" 2>/dev/null | head -n 1)"
echo "influx_retention=$(sed -n 's/^ROVER_CC_INFLUX_RETENTION=//p' "$CFG/stack.env" 2>/dev/null | head -n 1)"
echo "mosquitto_version=$(docker exec $SELF mosquitto_sub -h 127.0.0.1 -p 1883 -t '$SYS/broker/version' -C 1 -W 3 2>/dev/null | head -n 1)"
if [ -n "$CID" ]; then
    echo "bridge_state=$(docker exec $SELF mosquitto_sub -h 127.0.0.1 -p 1883 -t "\$SYS/broker/connection/$CID/state" -C 1 -W 3 2>/dev/null | tail -n 1)"
else
    echo "bridge_state="
fi
curl -s -m 5 http://127.0.0.1:8080/api/status 2>/dev/null | python3 -c '
import json, sys
try:
    d = json.load(sys.stdin)
except Exception:
    print("armed=unknown"); print("health_stale=unknown"); sys.exit(0)
h = d.get("health") or {}
data = h.get("data")
if not data:
    print("armed=unknown"); print("health_stale=" + str(h.get("stale", "unknown")).lower())
else:
    print("armed=" + str(bool((data.get("px4") or {}).get("armed", False))).lower())
    print("health_stale=" + str(bool(h.get("stale", False))).lower())
    print("readiness=" + str((data.get("readiness") or {}).get("state", "")))
' 2>/dev/null || { echo "armed=unknown"; echo "health_stale=unknown"; }
echo "disk_free_gb=$(df -BG --output=avail / 2>/dev/null | tail -n 1 | tr -dc 0-9)"
REMOTE
}

if [[ "${TARGET}" == "--local" ]]; then
    out="$(remote_body | bash -s 2>&1)"
else
    out="$(remote_body | timeout 60 ssh -o BatchMode=yes -o ConnectTimeout=15 "${TARGET}" 'bash -s' 2>&1)"
    rc=$?
    if grep -q 'login.tailscale.com' <<< "${out}"; then
        echo "Tailscale SSH wants a browser approval (check mode):"
        grep -o 'https://login.tailscale.com[^ ]*' <<< "${out}" | head -n 1
        exit 2
    fi
    if ! grep -q '^host=' <<< "${out}"; then
        echo "INCONCLUSIVE: ${TARGET} did not answer (ssh exit ${rc}): $(head -n 2 <<< "${out}" | tr '\n' ' ')"
        echo "Nothing was checked. Is it powered, and on the tailnet (tailscale-xavier status)?"
        exit 2
    fi
fi
echo "${out}"

val() { sed -n "s/^$1=//p" <<< "${out}" | head -n 1; }
problems=()
[[ "$(val installer_has_rover_id)" =~ ^[1-9] ]] || problems+=("this checkout's installer has no --rover-id: put the commit with it on the rover first (runbook step 2)")
[[ "$(val dirty_files)" == 0 ]] || problems+=("the installer, its unit template or control_center/ has uncommitted changes in the rover's checkout ($(val dirty_files) files): the install would use them and the image would carry them")
[[ "$(val armed)" == false ]] || problems+=("the rover is not known to be disarmed (armed=$(val armed)): the installer restarts the Control Center broker")
[[ "$(val health_stale)" == false ]] || problems+=("the rover's own page shows no fresh health (health_stale=$(val health_stale))")
[[ "$(val cc_unit)" == "enabled active" ]] || problems+=("rover-control-center.service is '$(val cc_unit)', expected 'enabled active'")
[[ "$(val rover_units_broker)" == 127.0.0.1 ]] || problems+=("the rover units use broker '$(val rover_units_broker)', expected 127.0.0.1 (the installer's --now would restart them)")
[[ -n "$(val mirror_address)" ]] || problems+=("no mirror configured: give --mirror-host as well")
[[ -z "$(val mirror_address)" || "$(val bridge_state)" == 1 ]] || problems+=("the mirror bridge is not connected (state '$(val bridge_state)')")
[[ -n "$(val mosquitto_version)" ]] || problems+=("could not read the broker's Mosquitto version (spike ran on 2.1.2)")
echo
if (( ${#problems[@]} )); then
    echo "NOT READY:"
    printf '  - %s\n' "${problems[@]}"
    exit 1
fi
echo "READY: disarmed, page fresh, bridge connected, installer has --rover-id. Mosquitto $(val mosquitto_version)."
exit 0
