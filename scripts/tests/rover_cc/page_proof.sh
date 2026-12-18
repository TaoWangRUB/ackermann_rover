#!/usr/bin/env bash
# Page proof of the multi-rover Control Center (openspec change
# add-multi-rover-control-center, tasks 8.5 page part and 8.6): the real
# Control Center in a private proof stack (scripts/multi_rover_proof_stack.sh,
# fake rovers, no real rover and not the laptop's Control Center), its page in
# headless Chrome driven over CDP (page_proof.mjs), then the verdicts
# (page_proof_verdicts.py) from the stack's records and the page's network log.
#
#   scripts/tests/rover_cc/page_proof.sh [EVIDENCE_DIR]
#
# Runs, one after the other, each stack taken down afterwards: `up --single`
# (S1); `up --rovers alfa,bravo --sim sim` (M1-M6, and M9: it stops and starts
# this stack's own Control Center container); the same with --disarm-answer-s 3
# (M7: an answer that comes after a switch); the same with --disarm-answer none
# (M8: an E-STOP never answered). Arms and drives only the fake rover alfa of
# its own stack. Evidence (screenshots, network logs, DOM
# readings, records, verdicts.txt) goes to EVIDENCE_DIR, default
# artifacts/ai/add-multi-rover-control-center/proof/page_<YYYYmmdd_HHMM>/ of
# the main checkout.
#
# Environment: PROOF_PROJECT (default mrpage), CC_PORT (default 18081),
# SIM_BROKER_PORT (default 18831), CDP_PORT (default 9334), CHROME (default
# google-chrome).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${HERE}/../../.." && pwd)"
MAIN_DIR="$(cd "$(git -C "${REPO_DIR}" rev-parse --git-common-dir)/.." && pwd)"
STACK="${REPO_DIR}/scripts/multi_rover_proof_stack.sh"
export PROOF_PROJECT="${PROOF_PROJECT:-mrpage}"
export CC_PORT="${CC_PORT:-18081}"
export SIM_BROKER_PORT="${SIM_BROKER_PORT:-18831}"
CDP_PORT="${CDP_PORT:-9334}"
CHROME="${CHROME:-google-chrome}"
EVID="${1:-${MAIN_DIR}/artifacts/ai/add-multi-rover-control-center/proof/page_$(date +%Y%m%d_%H%M)}"

log() { printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*"; }
die() { echo "ERROR: $*" >&2; exit 1; }

for port in "${CC_PORT}" "${SIM_BROKER_PORT}" "${CDP_PORT}"; do
    ! ss -Hltn "sport = :${port}" | grep -q . || die "port ${port} is in use"
done
mkdir -p "${EVID}/single" "${EVID}/multi"
EVID="$(cd "${EVID}" && pwd)"
PROFILE="$(mktemp -d)"
CHROME_PID=""
CURRENT_STACK=""

cleanup() {
    if [[ -n "${CURRENT_STACK}" ]]; then
        "${STACK}" down --dir "${CURRENT_STACK}" || true
    fi
    if [[ -n "${CHROME_PID}" ]]; then
        kill "${CHROME_PID}" 2>/dev/null || true
        wait "${CHROME_PID}" 2>/dev/null || true
    fi
    rm -rf "${PROFILE}"
}
trap cleanup EXIT

log "evidence: ${EVID}"
"${CHROME}" --headless=new --remote-debugging-port="${CDP_PORT}" --remote-allow-origins='*' \
    --user-data-dir="${PROFILE}" --no-first-run --disable-gpu about:blank > "${EVID}/chrome.log" 2>&1 &
CHROME_PID=$!
for _ in $(seq 1 20); do
    curl -sf "http://127.0.0.1:${CDP_PORT}/json/version" > /dev/null && break
    sleep 0.5
done
curl -sf "http://127.0.0.1:${CDP_PORT}/json/version" > /dev/null || die "Chrome's debugging port did not answer"

run_case() {  # name, stack options...
    local name="$1"; shift
    CURRENT_STACK="${EVID}/stack_${name}"
    log "stack for ${name}: $*"
    "${STACK}" up --dir "${CURRENT_STACK}" "$@" 2>&1 | tee "${EVID}/stack_${name}_up.log"
    # Read, not sourced: stack.env has unquoted lists (FAKE_ROVERS=alfa bravo).
    CC_URL="$(sed -n 's/^CC_URL=//p' "${CURRENT_STACK}/stack.env")"
    mkdir -p "${EVID}/${name}"
    curl -sf "${CC_URL}/api/rovers" > "${EVID}/${name}/api_rovers.json"
    CC_CONTAINER="${PROOF_PROJECT}-cc-1" \
        node "${HERE}/page_proof.mjs" "${CDP_PORT}" "${CC_URL}" "${name}" "${EVID}/${name}"
    "${STACK}" down --dir "${CURRENT_STACK}"
    CURRENT_STACK=""
}

run_case single --single
run_case multi --rovers alfa,bravo --sim sim
run_case m7 --rovers alfa,bravo --sim sim --disarm-answer-s 3
run_case m8 --rovers alfa,bravo --sim sim --disarm-answer none

python3 "${HERE}/page_proof_verdicts.py" "${EVID}"
