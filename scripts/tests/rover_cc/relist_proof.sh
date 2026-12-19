#!/usr/bin/env bash
# Proof that an open Control Center page follows a changed rover list without
# a reload (control-center spec, scenario "An open page follows a changed rover
# list"). The real Control Center in a private proof stack
# (scripts/multi_rover_proof_stack.sh: fake rovers, its own compose project and
# loopback port; never the laptop's Control Center, the TX1 or a rover), ONE
# page in headless Chrome over CDP kept open while the stack restarts with
# another `rovers:` list (relist_proof.mjs), a host poller of /api/rovers
# (curl every 0.5 s), then the verdicts (relist_proof_verdicts.py).
#
#   scripts/tests/rover_cc/relist_proof.sh [EVIDENCE_DIR]
#
# Phases: single -> [alfa] (Alfa clicked) -> 15 s down -> [alfa, bravo] (Bravo
# clicked) -> [alfa] -> single. Nothing is armed, driven or commanded. Evidence
# goes to EVIDENCE_DIR, default artifacts/ai/cc-list-refresh/proof_<YYYYmmdd_HHMM>/
# of the main checkout.
#
# Environment: PROOF_PROJECT (default mrrelist), CC_PORT (default 18082),
# CDP_PORT (default 9334), CHROME (default google-chrome), UI_DIR (the built
# page, default control_center/ui/dist of this checkout).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${HERE}/../../.." && pwd)"
MAIN_DIR="$(cd "$(git -C "${REPO_DIR}" rev-parse --git-common-dir)/.." && pwd)"
STACK="${REPO_DIR}/scripts/multi_rover_proof_stack.sh"
export PROOF_PROJECT="${PROOF_PROJECT:-mrrelist}"
export CC_PORT="${CC_PORT:-18082}"
CDP_PORT="${CDP_PORT:-9334}"
CHROME="${CHROME:-google-chrome}"
export UI_DIR="${UI_DIR:-${REPO_DIR}/control_center/ui/dist}"
EVID="${1:-${MAIN_DIR}/artifacts/ai/cc-list-refresh/proof_$(date +%Y%m%d_%H%M)}"

log() { printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*"; }
die() { echo "ERROR: $*" >&2; exit 1; }

for port in "${CC_PORT}" "${CDP_PORT}"; do
    ! ss -Hltn "sport = :${port}" | grep -q . || die "port ${port} is in use"
done
mkdir -p "${EVID}"
EVID="$(cd "${EVID}" && pwd)"
PROFILE="$(mktemp -d)"
CHROME_PID=""
POLL_PID=""

cleanup() {
    [[ -z "${POLL_PID}" ]] || kill "${POLL_PID}" 2>/dev/null || true
    for dir in "${EVID}"/stack_p*; do
        [[ -f "${dir}/compose.yaml" ]] && "${STACK}" down --dir "${dir}" >/dev/null 2>&1 || true
    done
    if [[ -n "${CHROME_PID}" ]]; then
        kill "${CHROME_PID}" 2>/dev/null || true
        wait "${CHROME_PID}" 2>/dev/null || true
    fi
    rm -rf "${PROFILE}"
}
trap cleanup EXIT

log "evidence: ${EVID}"
{
    echo "commit $(git -C "${REPO_DIR}" rev-parse --short HEAD) $(git -C "${REPO_DIR}" status --porcelain -- control_center | wc -l) changed files under control_center"
    echo "page ${UI_DIR}: $(ls "${UI_DIR}/assets")"
} > "${EVID}/build.txt"
"${CHROME}" --headless=new --remote-debugging-port="${CDP_PORT}" --remote-allow-origins='*' \
    --user-data-dir="${PROFILE}" --no-first-run --disable-gpu about:blank > "${EVID}/chrome.log" 2>&1 &
CHROME_PID=$!
for _ in $(seq 1 20); do
    curl -sf "http://127.0.0.1:${CDP_PORT}/json/version" > /dev/null && break
    sleep 0.5
done
curl -sf "http://127.0.0.1:${CDP_PORT}/json/version" > /dev/null || die "Chrome's debugging port did not answer"

# Host times of every /api/rovers answer (or none), every 0.5 s.
(
    while true; do
        t="$(date +%s%3N)"
        body="$(curl -s -m 1 -w '\n%{http_code}' "http://127.0.0.1:${CC_PORT}/api/rovers" 2>/dev/null || true)"
        code="$(tail -n1 <<< "${body}")"; body="$(sed '$d' <<< "${body}")"
        python3 -c 'import json,sys; print(json.dumps({"t": int(sys.argv[1]), "http": sys.argv[2], "body": sys.argv[3]}))' \
            "${t}" "${code:-000}" "${body}" >> "${EVID}/rovers_poll.jsonl"
        sleep 0.5
    done
) &
POLL_PID=$!

rc=0
node "${HERE}/relist_proof.mjs" "${CDP_PORT}" "http://127.0.0.1:${CC_PORT}" "${STACK}" "${EVID}" || rc=$?
log "runner exit ${rc}"
kill "${POLL_PID}" 2>/dev/null || true; POLL_PID=""
python3 "${HERE}/relist_proof_verdicts.py" "${EVID}" || rc=$?
exit "${rc}"
