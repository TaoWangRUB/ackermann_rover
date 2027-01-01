#!/usr/bin/env bash
# Tests for scripts/install_rover_control_center.sh that change nothing on
# this machine: it runs against a temporary directory as its root
# (ROVER_CC_ROOT). No sudo, docker or systemctl command runs. The rover's own
# Wi-Fi network has its own tests: scripts/tests/rover_net.
#
# Usage: scripts/tests/rover_cc/test_installers.sh      (exit 0 = all passed)
#
# "check && pass || fail" throughout: pass only prints, so fail runs exactly
# when the check failed.
# shellcheck disable=SC2015
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
CC="${REPO_DIR}/scripts/install_rover_control_center.sh"
WORK="$(mktemp -d)"
trap 'rm -rf "${WORK}"' EXIT
failures=0
pass() { echo "  ok    $*"; }
fail() { echo "  FAIL  $*"; failures=$(( failures + 1 )); }
expect() {  # expect DESCRIPTION COMMAND...: the command succeeds
    local what="$1"; shift
    if "$@" >/dev/null 2>&1; then pass "${what}"; else fail "${what}"; fi
}
refuses() {  # refuses DESCRIPTION PATTERN COMMAND...: fails with ERROR matching PATTERN
    local what="$1" pattern="$2" out; shift 2
    if out="$("$@" 2>&1)"; then fail "${what} (was accepted)"
    elif grep -q "ERROR.*${pattern}" <<< "${out}"; then pass "${what}"
    else fail "${what} (wrong message: $(grep ERROR <<< "${out}" | head -n 1))"; fi
}
tree_sum() { (cd "$1" && find . -type f -exec sha256sum {} + | sort); }
# The installer's own topic lists ("TOPIC QOS" entries of NAME=( ... )): the counts
# and the topics below follow them, so a topic added there cannot leave this test stale.
array_entries() {
    awk -v name="$1" '$0 ~ "^" name "=\\(" { on = 1 } on { print } on && /\)/ { exit }' "${CC}" \
        | grep -o '"rover/[^"]*"' | tr -d '"'
}

echo "Static checks"
for f in "${CC}" "${SCRIPT_DIR}/test_bridge.sh" "${SCRIPT_DIR}/test_bridge_rover_id.sh" "$0"; do
    expect "bash -n $(basename "${f}")" bash -n "${f}"
done
if command -v shellcheck >/dev/null; then
    expect "shellcheck (installer, the three tests)" shellcheck -x "${CC}" "${SCRIPT_DIR}/test_bridge.sh" "${SCRIPT_DIR}/test_bridge_rover_id.sh" "$0"
fi

# ── Control Center installer ─────────────────────────────────────────
echo "Control Center installer"
CC_ROOT="${WORK}/cc"
mkdir -p "${CC_ROOT}/etc/default"
cat > "${CC_ROOT}/etc/default/rover-stack" <<'EOF'
# Settings for the rover systemd units (written by scripts/install_rover_service.sh).
ROVER_BROKER_HOST=100.124.173.51
ROVER_STACK_ARGS="--t265-odom --nav2 --with-telemetry --broker-host=100.124.173.51"
ROVER_STACK_START_DELAY_S=20
ROVER_BENCH_MODE=true
EOF
cc() { ROVER_CC_ROOT="${CC_ROOT}" ROVER_CC_TAILNET_IP=100.86.179.22 "${CC}" "$@"; }

before="$(tree_sum "${CC_ROOT}")"
cc --dry-run --now --mirror-host=100.124.173.51 > "${WORK}/cc-dry.txt" 2>&1 && pass "dry run succeeds" || fail "dry run"
[[ "$(tree_sum "${CC_ROOT}")" == "${before}" ]] && pass "dry run writes nothing" || fail "dry run wrote files"
grep -q 'would write /etc/rover-control-center/mosquitto.conf' "${WORK}/cc-dry.txt" && pass "dry run shows the files" || fail "dry run shows the files"
grep -q 'would run: .*systemctl restart rover-control-center.service' "${WORK}/cc-dry.txt" && pass "dry run shows the commands" || fail "dry run shows the commands"

cc --mirror-host=100.124.173.51 > "${WORK}/cc-1.txt" 2>&1
grep -q '^ROVER_BROKER_HOST=100.124.173.51$' "${CC_ROOT}/etc/default/rover-stack" \
    && pass "no switch while the local broker is not running" || fail "switched without a running broker"
conf="${CC_ROOT}/etc/rover-control-center/mosquitto.conf"
[[ "$(grep -c '^listener' "${conf}")" == 1 ]] && grep -q '^listener 1883 127.0.0.1$' "${conf}" \
    && pass "broker listens on 127.0.0.1:1883 only" || fail "broker listeners"
grep -q '^topic rover/cmd/# ' "${conf}" && fail "bridge must not take rover/cmd/# in" || pass "command topics named one by one"
grep -q '^cleansession true$' "${conf}" && grep -q '^local_cleansession true$' "${conf}" \
    && pass "clean sessions on both ends" || fail "clean sessions"
want_in="$(array_entries IN_TOPICS | wc -l)"; want_out="$(array_entries OUT_TOPICS | wc -l)"
[[ "${want_in}" -gt 0 && "${want_out}" -gt 0 \
    && "$(grep -c '^topic .* in ' "${conf}")" == "${want_in}" && "$(grep -c '^topic .* out ' "${conf}")" == "${want_out}" ]] \
    && pass "${want_in} topics in, ${want_out} out (the installer's lists)" || fail "topic counts (want ${want_in} in, ${want_out} out)"
# Without a rover id the bridge is what it was before --rover-id existed, byte for byte
# (golden/mosquitto_mirror.conf; its host name is @HOST@). Change the golden file only
# when the single-rover bridge is meant to change.
this_host="$(hostname -s 2>/dev/null || echo rover)"; this_host="${this_host//[^A-Za-z0-9_-]/-}"
sed "s/rover-bridge-${this_host}/rover-bridge-@HOST@/g" "${conf}" | diff -q - "${SCRIPT_DIR}/golden/mosquitto_mirror.conf" >/dev/null \
    && pass "no rover id: the bridge is the single-rover one, byte for byte" || fail "no rover id: the bridge differs from golden/mosquitto_mirror.conf"
if command -v python3 >/dev/null && python3 -c 'import yaml' 2>/dev/null; then
    hosts="$(cd "${REPO_DIR}/control_center" && python3 -c '
import sys, yaml
from cc.dashboard_server import listen_hosts
print(",".join(listen_hosts(yaml.safe_load(open(sys.argv[1]))["dashboard"])))' \
        "${CC_ROOT}/etc/rover-control-center/control_center.yaml" 2>/dev/null || true)"
    [[ "${hosts}" == "127.0.0.1,100.86.179.22,10.43.0.1" ]] \
        && pass "page addresses as the Control Center reads them: ${hosts}" || fail "page addresses: '${hosts}'"
fi

cc --now --mirror-host=100.124.173.51 > "${WORK}/cc-2.txt" 2>&1
grep -q '^ROVER_BROKER_HOST=127.0.0.1$' "${CC_ROOT}/etc/default/rover-stack" \
    && grep -q -- '--broker-host=127.0.0.1"$' "${CC_ROOT}/etc/default/rover-stack" \
    && pass "--now switches both values" || fail "--now switch"
grep -q '^ROVER_BENCH_MODE=true$' "${CC_ROOT}/etc/default/rover-stack" && pass "other settings kept" || fail "other settings lost"
grep -q '^ROVER_BROKER_HOST=100.124.173.51$' "${CC_ROOT}/etc/default/rover-stack.before-rover-cc" \
    && pass "backup holds the previous broker" || fail "backup"
cc --now --mirror-host=100.124.173.51 > "${WORK}/cc-3.txt" 2>&1
! grep -qE '^  (writing|updating) ' "${WORK}/cc-3.txt" && pass "a re-run changes nothing" || fail "re-run changed files"
grep -q '^ROVER_BROKER_HOST=100.124.173.51$' "${CC_ROOT}/etc/default/rover-stack.before-rover-cc" \
    && pass "a re-run keeps the original backup" || fail "re-run overwrote the backup"
cc --uninstall --now > "${WORK}/cc-4.txt" 2>&1
grep -q '^ROVER_BROKER_HOST=100.124.173.51$' "${CC_ROOT}/etc/default/rover-stack" \
    && grep -q -- '--broker-host=100.124.173.51"$' "${CC_ROOT}/etc/default/rover-stack" \
    && pass "--uninstall restores both values" || fail "uninstall restore"
[[ ! -e "${CC_ROOT}/etc/systemd/system/rover-control-center.service" && ! -e "${CC_ROOT}/etc/sysctl.d/60-rover-control-center.conf" ]] \
    && pass "--uninstall --now removes the unit and the sysctl file" || fail "uninstall leftovers"

# ── Rover id on the mirror ───────────────────────────────────────────
echo "Rover id on the mirror (--rover-id)"
ID_ROOT="${WORK}/cc-id"
mkdir -p "${ID_ROOT}/etc/default"
cp "${CC_ROOT}/etc/default/rover-stack.before-rover-cc" "${ID_ROOT}/etc/default/rover-stack"
idcc() { ROVER_CC_ROOT="${ID_ROOT}" ROVER_CC_TAILNET_IP=100.86.179.22 "${CC}" "$@"; }
idconf="${ID_ROOT}/etc/rover-control-center/mosquitto.conf"
idcc --mirror-host=100.124.173.51 --rover-id=arcanine > "${WORK}/id-1.txt" 2>&1
[[ "$(grep -c '^topic ' "${idconf}")" == "$(( want_in + want_out ))" ]] \
    && ! grep '^topic ' "${idconf}" | grep -vqE '^topic [a-z_/#]+ (in|out) [012] rover/ rover/arcanine/$' \
    && pass "every topic line maps rover/ to rover/arcanine/ (local and remote prefix)" || fail "topic lines with a rover id"
! grep -q '^topic rover/' "${idconf}" && pass "no topic line is left in the single-rover form" || fail "a topic line without the mapping"
for dir in in out; do
    diff -q <(grep "^topic .* ${dir} " "${idconf}" | awk '{ print "rover/" $2, $4 }' | sort) \
            <(array_entries "${dir^^}_TOPICS" | sort) >/dev/null \
        && pass "the ${dir} list is the installer's, topic and QoS" || fail "the ${dir} list differs from the installer's"
done
grep -q '^remote_clientid rover-bridge-arcanine$' "${idconf}" \
    && pass "bridge client id comes from the rover id" || fail "bridge client id"
[[ "$(grep -c '^# rover id: arcanine$' "${idconf}")" == 1 ]] && pass "the id is written once, where --status reads it" || fail "id comment"
grep -q 'rover id:  arcanine' "${WORK}/id-1.txt" && grep -q 'must list arcanine under rovers:' "${WORK}/id-1.txt" \
    && pass "the install says the Control Center there must list the id" || fail "install message"
idcc --mirror-host=100.124.173.51 --rover-id=bulbasaur > "${WORK}/id-2.txt" 2>&1
[[ "$(sed -n 's/^remote_clientid //p' "${idconf}")" == rover-bridge-bulbasaur ]] \
    && pass "a second id gives a second client id (two rovers on one host do not collide)" || fail "second client id"
idcc --mirror-host=100.124.173.51 > "${WORK}/id-3.txt" 2>&1
sed "s/rover-bridge-${this_host}/rover-bridge-@HOST@/g" "${idconf}" | diff -q - "${SCRIPT_DIR}/golden/mosquitto_mirror.conf" >/dev/null \
    && pass "a re-run without --rover-id removes the mapping (back to golden)" || fail "re-run without --rover-id"
accepts_ids() {
    local id
    for id in nano-2 sim_1 0abc abcdefghijklmnopqrstuvwxyz012345; do
        [[ ${#id} -le 32 ]] || return 1
        idcc --dry-run --mirror-host=100.124.173.51 --rover-id="${id}" || return 1
    done
}
expect "ids of the grammar are accepted (nano-2, sim_1, 32 characters)" accepts_ids
refuses "id with upper case" "not a rover id" idcc --dry-run --mirror-host=100.124.173.51 --rover-id=Arcanine
# In a UTF-8 locale glibc's [a-z] also matches letters such as ä and é (measured
# 2026-12-19 on the Nano's glibc 2.27 and this laptop's 2.39); the installer
# matches in the C locale. Without that, this case fails (mutation-checked).
LC_ALL=en_US.UTF-8 refuses "id with a non-ASCII letter (en_US.UTF-8)" "not a rover id" \
    idcc --dry-run --mirror-host=100.124.173.51 --rover-id=ärcanine
refuses "id with a slash" "not a rover id" idcc --dry-run --mirror-host=100.124.173.51 --rover-id=a/b
refuses "id with a wildcard" "not a rover id" idcc --dry-run --mirror-host=100.124.173.51 --rover-id=a+b
refuses "id that is a wildcard" "not a rover id" idcc --dry-run --mirror-host=100.124.173.51 '--rover-id=#'
refuses "empty id" "not a rover id" idcc --dry-run --mirror-host=100.124.173.51 --rover-id=
refuses "id starting with a hyphen" "not a rover id" idcc --dry-run --mirror-host=100.124.173.51 --rover-id=-x
refuses "id starting with an underscore" "not a rover id" idcc --dry-run --mirror-host=100.124.173.51 --rover-id=_x
refuses "33 characters" "not a rover id" idcc --dry-run --mirror-host=100.124.173.51 --rover-id=abcdefghijklmnopqrstuvwxyz0123456
for word in health alerts cmd; do
    refuses "reserved id ${word}" "reserved" idcc --dry-run --mirror-host=100.124.173.51 --rover-id="${word}"
done
refuses "id without --mirror-host" "needs --mirror-host" idcc --dry-run --rover-id=arcanine
refuses "id with --uninstall" "belongs to an install" idcc --uninstall --rover-id=arcanine
refuses "id with --status" "belongs to an install" idcc --status --rover-id=arcanine
before_refusal="$(tree_sum "${ID_ROOT}")"
idcc --mirror-host=100.124.173.51 --rover-id=Bad >/dev/null 2>&1 || true
[[ "$(tree_sum "${ID_ROOT}")" == "${before_refusal}" ]] && pass "a refused id changes nothing" || fail "a refused id wrote files"

refuses "page on 0.0.0.0" "every address" cc --dry-run --page-hosts=0.0.0.0
# The same address in other spellings (task 8.5): zeros, brackets, a zone, IPv4 written as IPv6.
for every in 000.0.0.0 0.00.000.0 :: ::0 0::0 0:0:0:0:0:0:0:0 0000:0000:0000:0000:0000:0000:0000:0000 \
             '[::]' '[::0]' '[0:0:0:0:0:0:0:0]' '::%wlan0' '[::0%wlan0]' '[::]%wlan0' \
             ::ffff:0:0 ::FFFF:0000:0000 0:0:0:0:0:ffff:0:0 ::ffff:0.0.0.0 ::0.0.0.0 \
             0:0:0:0:0:ffff:: 0:0:0:0:0:FFFF::0 0:0:0:0:0:ffff:0::; do
    refuses "page on ${every}" "every address" cc --dry-run --page-hosts="127.0.0.1,${every}"
done
expect "other addresses with zeros in them are not that one" \
    cc --dry-run --page-hosts=10.0.0.0,0.0.0.10,::1,fd00::,fd7a:0:0::1,::ffff:0:1,1::ffff:0:0
refuses "page on a name" "not an IP address" cc --dry-run --page-hosts=rover.local
refuses "mirror to itself" "own broker" cc --dry-run --mirror-host=127.0.0.1
refuses "bad retention" "retention" cc --dry-run --retention=forever
joined="$(ip -4 -o addr show 2>/dev/null | awk '$2 ~ /^(wl|en|eth)/ { split($4, a, "/"); print a[1]; exit }')"
if [[ -n "${joined}" ]]; then
    refuses "page on a joined network's address (${joined})" "a network the rover joins" cc --dry-run --page-hosts="${joined}"
fi

# The rover's own network is up (task 8.6): a fake `ip` gives wlan0 its address, and eth0 one
# of a network the rover joined.
mkdir -p "${WORK}/ip-bin"
cat > "${WORK}/ip-bin/ip" <<'EOF'
#!/bin/sh
echo "1: lo    inet 127.0.0.1/8 scope host lo"
echo "2: eth0    inet 192.168.77.5/24 brd 192.168.77.255 scope global eth0"
echo "3: wlan0    inet 10.43.0.1/24 brd 10.43.0.255 scope global wlan0"
echo "3: wlan0    inet 192.168.78.5/24 scope global secondary wlan0"
EOF
chmod +x "${WORK}/ip-bin/ip"
apcc() { PATH="${WORK}/ip-bin:${PATH}" cc "$@"; }
apcc --dry-run > "${WORK}/ap-1.txt" 2>&1 \
    && grep -q '^  page: *port 8080 on 127.0.0.1 100.86.179.22 10.43.0.1$' "${WORK}/ap-1.txt" \
    && pass "the default addresses while the rover's own network is up" \
    || fail "the default addresses while the rover's own network is up ($(grep ERROR "${WORK}/ap-1.txt" | head -n 1))"
expect "10.43.0.1 given while the rover's own network is up" apcc --dry-run --page-hosts=127.0.0.1,10.43.0.1
refuses "a joined network's address on eth0 (fake)" "a network the rover joins" apcc --dry-run --page-hosts=10.43.0.1,192.168.77.5
refuses "another address on wlan0 (fake)" "a network the rover joins" apcc --dry-run --page-hosts=10.43.0.1,192.168.78.5

echo
if (( failures )); then echo "FAILED: ${failures}"; exit 1; fi
echo "PASSED"
