#!/usr/bin/env bash
# Test that --rover-id of scripts/install_rover_control_center.sh keeps rovers
# and their commands apart. Three scratch brokers (eclipse-mosquitto:2, host
# network, loopback only): "shared" on 127.0.0.1:1886 (the Control Center's
# broker, a plain broker) and two rovers, "arcanine" on 1885 and "bulbasaur" on
# 1887, each with the configuration the installer generates for its id.
#
# Proves, for every topic the bridge carries: telemetry, alerts and ACKs of a
# rover arrive on the shared broker as rover/<id>/..., and only as that; a
# command published for one id reaches that rover once and no other; a command
# for no id, or for an id no rover holds, reaches no rover; a command given on
# a rover's own broker does not leave it; both bridges stay connected side by
# side. Design: openspec/changes/archive/2026-12-19-add-multi-rover-control-center (D2, D10).
#
# Runs on a development machine with Docker. Touches nothing else: the
# installer runs with ROVER_CC_ROOT (a temporary directory), and the only change
# to each generated mosquitto.conf is the listener port. It never uses the
# Control Center's broker on 1883 or any rover.
#
# Usage: scripts/tests/rover_cc/test_bridge_rover_id.sh      (exit 0 = all passed)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
INSTALLER="${REPO_DIR}/scripts/install_rover_control_center.sh"
IMAGE="${MOSQUITTO_IMAGE:-eclipse-mosquitto:2}"   # MOSQUITTO_IMAGE: another version, e.g. the one a rover runs (task 3.1)
SHARED_PORT=1886
A_ID=arcanine; A_PORT=1885
B_ID=bulbasaur; B_PORT=1887
SHARED_CT="rcc-idtest-shared"; A_CT="rcc-idtest-${A_ID}"; B_CT="rcc-idtest-${B_ID}"
LISTEN_S=25

# Topics as the installer lists them (the same reading as test_bridge.sh).
array_topics() {
    awk -v name="$1" '$0 ~ "^" name "=\\(" { on = 1 } on { print } on && /\)/ { exit }' "${INSTALLER}" \
        | grep -o '"rover/[^ "]*' | tr -d '"'
}
mapfile -t OUT_TOPICS < <(array_topics OUT_TOPICS)
mapfile -t IN_TOPICS < <(array_topics IN_TOPICS)
(( ${#OUT_TOPICS[@]} > 0 && ${#IN_TOPICS[@]} > 0 )) || { echo "could not read the topic lists from ${INSTALLER}"; exit 1; }
concrete() { if [[ "$1" == */# ]]; then echo "${1%#}overall ${1%#}px4_hw"; else echo "$1"; fi; }

WORK="$(mktemp -d)"
cleanup() {
    docker rm -f "${SHARED_CT}" "${A_CT}" "${B_CT}" >/dev/null 2>&1 || true
    rm -rf "${WORK}"
}
trap cleanup EXIT

for port in "${SHARED_PORT}" "${A_PORT}" "${B_PORT}"; do
    if ss -Hltn "sport = :${port}" | grep -q .; then echo "port ${port} is in use; stop that first"; exit 1; fi
done
docker image inspect "${IMAGE}" >/dev/null 2>&1 || { echo "${IMAGE} is not present locally (docker pull ${IMAGE})"; exit 1; }

# ── Configuration from the installer, one per rover id ───────────────
gen_rover() {  # gen_rover ID PORT
    local root="${WORK}/root-$1" generated
    mkdir -p "${root}/etc/default"
    printf 'ROVER_BROKER_HOST=127.0.0.1\nROVER_STACK_ARGS="--with-telemetry --broker-host=127.0.0.1"\n' > "${root}/etc/default/rover-stack"
    ROVER_CC_ROOT="${root}" "${INSTALLER}" --no-switch --page-hosts=127.0.0.1 \
        --mirror-host="127.0.0.1:${SHARED_PORT}" --rover-id="$1" > "${WORK}/installer-$1.log" 2>&1 \
        || { cat "${WORK}/installer-$1.log"; exit 1; }
    generated="${root}/etc/rover-control-center/mosquitto.conf"
    sed "s/^listener 1883 127.0.0.1\$/listener $2 127.0.0.1/" "${generated}" > "${WORK}/rover-$1.conf"
    [[ "$(diff "${generated}" "${WORK}/rover-$1.conf" | grep -c '^[<>]' || true)" == 2 ]] \
        || { echo "expected exactly one changed line (the listener) for $1"; exit 1; }
    chmod 644 "${WORK}/rover-$1.conf"
}
gen_rover "${A_ID}" "${A_PORT}"
gen_rover "${B_ID}" "${B_PORT}"
printf 'listener %s 127.0.0.1\nallow_anonymous true\npersistence false\nlog_dest stdout\n' "${SHARED_PORT}" > "${WORK}/shared.conf"
chmod 644 "${WORK}/shared.conf"
echo "Bridge section for ${A_ID}:"
sed -n '/^# rover id/,$p' "${WORK}/rover-${A_ID}.conf" | grep -v '^#' | head -n 4 | sed 's/^/  /'

docker run -d --name "${SHARED_CT}" --network host -v "${WORK}/shared.conf:/mosquitto/config/mosquitto.conf:ro" "${IMAGE}" >/dev/null
docker run -d --name "${A_CT}" --network host -v "${WORK}/rover-${A_ID}.conf:/mosquitto/config/mosquitto.conf:ro" "${IMAGE}" >/dev/null
docker run -d --name "${B_CT}" --network host -v "${WORK}/rover-${B_ID}.conf:/mosquitto/config/mosquitto.conf:ro" "${IMAGE}" >/dev/null

bridge_state() {  # bridge_state CONTAINER PORT -> 1 when the bridge is up
    docker exec "$1" mosquitto_sub -p "$2" -t '$SYS/broker/connection/+/state' -C 1 -W 2 2>/dev/null || true
}
for pair in "${A_CT} ${A_PORT}" "${B_CT} ${B_PORT}"; do
    read -r ct port <<< "${pair}"
    state=""
    for _ in {1..20}; do
        state="$(bridge_state "${ct}" "${port}")"
        [[ "${state}" == 1 ]] && break
        sleep 1
    done
    [[ "${state}" == 1 ]] || { echo "bridge of ${ct} did not connect"; docker logs "${ct}"; exit 1; }
done
echo "Both bridges connected."

# ── Traffic ──────────────────────────────────────────────────────────
docker exec "${SHARED_CT}" mosquitto_sub -p "${SHARED_PORT}" -t 'rover/#' -v -W "${LISTEN_S}" > "${WORK}/shared.seen" 2>/dev/null &
s1=$!
docker exec "${A_CT}" mosquitto_sub -p "${A_PORT}" -t 'rover/#' -v -W "${LISTEN_S}" > "${WORK}/a.seen" 2>/dev/null &
s2=$!
docker exec "${B_CT}" mosquitto_sub -p "${B_PORT}" -t 'rover/#' -v -W "${LISTEN_S}" > "${WORK}/b.seen" 2>/dev/null &
s3=$!
sleep 2

# One shell script per broker, run inside its container (fast, no docker exec per message).
: > "${WORK}/pub-shared.sh"; : > "${WORK}/pub-a.sh"; : > "${WORK}/pub-b.sh"
addpub() {  # addpub FILE PORT QOS TOPIC PAYLOAD
    printf 'mosquitto_pub -p %s -q %s -t %s -m %s\n' "$2" "$3" "$4" "$5" >> "$1"
}
for pattern in "${OUT_TOPICS[@]}"; do
    for topic in $(concrete "${pattern}"); do
        addpub "${WORK}/pub-a.sh" "${A_PORT}" 1 "${topic}" "${A_ID}-out"
        addpub "${WORK}/pub-b.sh" "${B_PORT}" 1 "${topic}" "${B_ID}-out"
    done
done
for topic in "${IN_TOPICS[@]}"; do
    suffix="${topic#rover/}"
    addpub "${WORK}/pub-shared.sh" "${SHARED_PORT}" 2 "rover/${A_ID}/${suffix}" "for-${A_ID}"
    addpub "${WORK}/pub-shared.sh" "${SHARED_PORT}" 2 "rover/${B_ID}/${suffix}" "for-${B_ID}"
    addpub "${WORK}/pub-shared.sh" "${SHARED_PORT}" 2 "rover/${suffix}" "for-no-id"
    addpub "${WORK}/pub-shared.sh" "${SHARED_PORT}" 2 "rover/charmander/${suffix}" "for-unlisted"
    addpub "${WORK}/pub-a.sh" "${A_PORT}" 2 "${topic}" "local-${A_ID}"
done
docker exec -i "${SHARED_CT}" sh < "${WORK}/pub-shared.sh"
docker exec -i "${A_CT}" sh < "${WORK}/pub-a.sh"
docker exec -i "${B_CT}" sh < "${WORK}/pub-b.sh"
wait "${s1}" "${s2}" "${s3}" || true

# ── Checks ───────────────────────────────────────────────────────────
count() { grep -cxF "$2 $3" "$1" || true; }   # count FILE TOPIC PAYLOAD
fail=0
total=0
check() {  # check WHAT FILE TOPIC PAYLOAD EXPECTED
    local n verdict="ok"
    n="$(count "$2" "$3" "$4")"
    total=$(( total + 1 ))
    if [[ "${n}" != "$5" ]]; then verdict="FAIL"; fail=$(( fail + 1 )); printf '  %-4s %-9s %-34s %-18s seen %s (want %s)\n' "${verdict}" "$1" "$3" "$4" "${n}" "$5"; fi
}
S="${WORK}/shared.seen"; A="${WORK}/a.seen"; B="${WORK}/b.seen"

echo "Telemetry, alerts and ACKs out (a count of 2 would be an echo or a loop):"
for pattern in "${OUT_TOPICS[@]}"; do
    for topic in $(concrete "${pattern}"); do
        suffix="${topic#rover/}"
        for id in "${A_ID}" "${B_ID}"; do
            other="${B_ID}"; [[ "${id}" == "${B_ID}" ]] && other="${A_ID}"
            check "out" "${S}" "rover/${id}/${suffix}" "${id}-out" 1
            check "out-bare" "${S}" "${topic}" "${id}-out" 0               # never in the single-rover form
            check "out-other" "${S}" "rover/${other}/${suffix}" "${id}-out" 0
        done
        check "cross" "${B}" "${topic}" "${A_ID}-out" 0                    # a's telemetry is not on b's broker
        check "cross" "${A}" "${topic}" "${B_ID}-out" 0
    done
done

echo "Commands in:"
for topic in "${IN_TOPICS[@]}"; do
    suffix="${topic#rover/}"
    check "to-a" "${A}" "${topic}" "for-${A_ID}" 1
    check "to-a-not-b" "${B}" "${topic}" "for-${A_ID}" 0
    check "to-b" "${B}" "${topic}" "for-${B_ID}" 1
    check "to-b-not-a" "${A}" "${topic}" "for-${B_ID}" 0
    check "no-id" "${A}" "${topic}" "for-no-id" 0
    check "no-id" "${B}" "${topic}" "for-no-id" 0
    check "unlisted" "${A}" "${topic}" "for-unlisted" 0
    check "unlisted" "${B}" "${topic}" "for-unlisted" 0
    # A command given on a's own broker stays there.
    check "local" "${A}" "${topic}" "local-${A_ID}" 1
    check "local" "${B}" "${topic}" "local-${A_ID}" 0
    check "local" "${S}" "${topic}" "local-${A_ID}" 0
    check "local" "${S}" "rover/${A_ID}/${suffix}" "local-${A_ID}" 0
done

taken_over="$(docker logs "${SHARED_CT}" 2>&1 | grep -c 'session taken over' || true)"
total=$(( total + 1 ))
if [[ "${taken_over}" != 0 ]]; then fail=$(( fail + 1 )); echo "  FAIL  bridges kicked each other off ${taken_over} time(s) on the shared broker"; fi
for pair in "${A_CT} ${A_PORT}" "${B_CT} ${B_PORT}"; do
    read -r ct port <<< "${pair}"
    total=$(( total + 1 ))
    if [[ "$(bridge_state "${ct}" "${port}")" != 1 ]]; then fail=$(( fail + 1 )); echo "  FAIL  bridge of ${ct} is not connected after the traffic"; fi
done

if (( fail )); then
    echo "FAILED: ${fail} of ${total} checks"
    docker logs "${SHARED_CT}" 2>&1 | tail -10
    exit 1
fi
echo "PASSED: ${total} checks: ${#IN_TOPICS[@]} command topics x (own id, other id, no id, unlisted id, local), ${#OUT_TOPICS[@]} telemetry patterns out, both bridges connected side by side."
