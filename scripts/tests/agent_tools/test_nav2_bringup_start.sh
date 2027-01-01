#!/usr/bin/env bash
# Test what a simulator session start does with the word of Nav2's lifecycle manager, without
# the dev container, tmux or a simulator:
#   - stage 6 of scripts/start_sim_session.sh, cut out of the script and run on a sim.log of this
#     test with ros_wait (RTAB-Map, bt_navigator: both pass, as on 2026-12-29), log, fail and
#     stage_done stubbed;
#   - scripts/run_scenario.sh in a temporary tree with fake dc.sh, start, stop and tmux: a failed
#     start is NOT RUN and starts no runner; with --all an aborted bringup is started once more.
#
# Usage: bash scripts/tests/agent_tools/test_nav2_bringup_start.sh   (exit 0 = all checks passed)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
T="$(mktemp -d)"
stop_fakes() {  # the processes the fake start left
    local p
    [[ -f "${T}/pids" ]] || return 0
    while read -r p; do kill "${p}" 2>/dev/null || true; done < "${T}/pids"
}
cleanup() {
    stop_fakes
    rm -rf "${T}"
}
trap cleanup EXIT

PASSED=0; FAILED=0; OUT=""; RC=0
ok()   { PASSED=$((PASSED + 1)); echo "  ok:   $*"; }
bad()  { FAILED=$((FAILED + 1)); echo "  FAIL: $*"; while IFS= read -r l; do echo "      | ${l}"; done <<< "${OUT}"; }
expect_rc()   { if [[ "${RC}" == "$1" ]]; then ok "exit ${RC}"; else bad "exit ${RC}, expected $1"; fi; }
expect_line() { if grep -Eq -- "$1" <<< "${OUT}"; then ok "line /$1/"; else bad "no line /$1/"; fi; }
expect_no()   { if grep -Eq -- "$1" <<< "${OUT}"; then bad "unexpected line /$1/"; else ok "no line /$1/"; fi; }
expect_calls() {  # expect_calls COUNT WORD: how often the fakes logged WORD
    local n; n="$(grep -c "^$2" "${T}/calls" || true)"
    if [[ "${n}" == "$1" ]]; then ok "$2 called ${n} times"; else bad "$2 called ${n} times, expected $1"; fi
}
case_() { echo; echo "== $*"; }

# The manager's real lines (sim.log of 2026-12-29, colour codes and carriage returns as logged).
MGR='[lifecycle_manager-24]'; MGRN='[lifecycle_manager_navigation]:'
B=$'\033[34m\033[1m'; E=$'\033[0m\033[0m'; CR=$'\r'
STARTING="$(printf "%s${CR}\n" \
    "${MGR} [INFO] [1798541406.014076917] ${MGRN} ${B}Starting managed nodes bringup...${E}" \
    "${MGR} [INFO] [1798541418.988806955] ${MGRN} ${B}Activating bt_navigator${E}")"
ACTIVE="$(printf "%s${CR}\n" \
    "${MGR} [INFO] [1798540994.070145757] ${MGRN} Server route_server connected with bond." \
    "${MGR} [INFO] [1798540994.070291590] ${MGRN} ${B}Managed nodes are active${E}")"
ABORTED="$(printf "%s${CR}\n" \
    "${MGR} [ERROR] [1798541421.274766869] ${MGRN} Failed to change state for node: bt_navigator. Exception: bt_navigator/get_state service client: async_send_request failed." \
    "${MGR} [ERROR] [1798541421.274968563] ${MGRN} Failed to bring up all requested nodes. Aborting bringup.")"

# ── stage 6 of start_sim_session.sh ──────────────────────────────────
S="${T}/state"; mkdir -p "${S}"
{
    echo 'set -euo pipefail'
    echo "STATE_DIR='${S}'"
    # shellcheck disable=SC2016  # expanded when the block runs
    echo '[[ ! -f "$1" ]] || source "$1"; STAGE_TIMEOUT="$2"'
    # shellcheck disable=SC2016
    echo 'log() { echo "LOG $*"; }; fail() { echo "FAILED: $*"; exit 1; }; stage_done() { echo "READY $*"; }; ros_wait() { echo "ROS_WAIT $*"; }'
    sed -n '/^# ── 6\. /,/^# ── 7\. /p' "${REPO_DIR}/scripts/start_sim_session.sh"
} > "${T}/stage6.sh"
run_stage() {  # run_stage STAGE_TIMEOUT
    local t0=${SECONDS}
    RC=0; OUT="$(bash "${T}/stage6.sh" "${REPO_DIR}/scripts/lib/nav2_manager.sh" "$1" 2>&1)" || RC=$?
    TOOK=$((SECONDS - t0))
}

case_ "stage 6: the manager reports its nodes active -> passes, with the waits it always had"
printf '%s\n' "${STARTING}" "${ACTIVE}" > "${S}/sim.log"
run_stage 30
expect_rc 0
expect_line '^READY 6 Nav2 active'
expect_line '^ROS_WAIT .*topic:\^/\(rtabmap/\)\?info\$'
expect_line '^ROS_WAIT .*lifecycle:/bt_navigator=active'

case_ "stage 6: the manager aborted, bt_navigator is active -> fails at once with the manager's error lines"
printf '%s\n' "${STARTING}" "${ABORTED}" > "${S}/sim.log"
run_stage 30
expect_rc 1
expect_line "^FAILED: Nav2's lifecycle manager aborted the bringup: Failed to change state for node: bt_navigator\. .*async_send_request failed\. / Failed to bring up all requested nodes\. Aborting bringup\. \(log ${S}/sim.log\)"
expect_no '^READY'
if (( TOOK < 10 )); then ok "after ${TOOK} s of a 30 s stage"; else bad "after ${TOOK} s, not at once"; fi

case_ "stage 6: neither word -> fails at the stage's time-out with the manager's last line; no sim.log likewise"
printf '%s\n' "${STARTING}" > "${S}/sim.log"
run_stage 2
expect_rc 1
expect_line "^FAILED: .*did not report its nodes active within 2 s\\. Its last line: \\[INFO\\] Activating bt_navigator \\(log ${S}/sim.log\\)"
rm "${S}/sim.log"
run_stage 1
expect_rc 1
expect_line '^FAILED: .*did not report its nodes active within 1 s\. No line of the manager in sim\.log \('

case_ "stage 6: the word comes while the stage waits -> waits for it"
printf '%s\n' "${STARTING}" > "${S}/sim.log"
( sleep 2; printf '%s\n' "${ACTIVE}" >> "${S}/sim.log" ) &
run_stage 30
wait
expect_rc 0
if (( TOOK >= 1 )); then ok "waited ${TOOK} s"; else bad "did not wait (${TOOK} s)"; fi

# ── run_scenario.sh ──────────────────────────────────────────────────
R="${T}/repo"; mkdir -p "${R}/scripts/lib" "${T}/bin" "${T}/run"
cp "${REPO_DIR}/scripts/run_scenario.sh" "${R}/scripts/"
cp "${REPO_DIR}"/scripts/lib/*.sh "${R}/scripts/lib/"
export FAKE_T="${T}"
cat > "${R}/scripts/lib/dc.sh" <<'EOF2'
# Fake dc.sh: the container runs, it lists two scenarios and describes each; no result comes back.
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
DC_CMD=("${FAKE_T}/bin/runner"); DC_FILES=(); _dc_args=()
dc_exec_args() { _dc_args=("$@"); }
dcomp() {
    case "$*" in
        ps*)          echo ackermann_slam ;;
        *--list*)     printf 'scenario_a\nscenario_b\n' ;;
        *--describe*) printf 'SCENARIO_NAME=%s\nSCENARIO_COURSE=hall\nSCENARIO_START_PLACE=start\nSCENARIO_LANE_CONTROLLER=any\nSCENARIO_COURSE_MARKERS=any\n' "${*##* }" ;;
        *)            return 1 ;;
    esac
}
EOF2
printf '#!/usr/bin/env bash\necho RUNNER >> "%s/calls"\n' "${T}" > "${T}/bin/runner"
printf '#!/usr/bin/env bash\nexit 1\n' > "${T}/bin/tmux"
# Fake start: the Nth start ends as the Nth word of FAKE_STARTS (aborted, other, ready, or refused:
# before it touches the state folder). Like the real one it empties the folder except scenarios/.
cat > "${R}/scripts/start_sim_session.sh" <<'EOF2'
#!/usr/bin/env bash
echo "START $*" >> "${FAKE_T}/calls"
n="$(grep -c '^START' "${FAKE_T}/calls")"
read -r -a how <<< "${FAKE_STARTS}"
d="${XDG_RUNTIME_DIR}/sim_session_197"; mkdir -p "${d}"
[[ "${how[n - 1]:-other}" != refused ]] || { echo "ERROR: UDP port 8888 is taken" >&2; exit 1; }
find "${d}" -mindepth 1 -maxdepth 1 ! -name scenarios -exec rm -rf {} +
echo "start ${n}" | tee "${d}/stages.txt" > "${d}/checks.log"
case "${how[n - 1]:-other}" in
    aborted) printf '%s\n' "${FAKE_ABORTED}" > "${d}/sim.log"; exit 1 ;;
    ready)   env SIM_SESSION=sim_session_197 sleep 120 < /dev/null > /dev/null 2>&1 &
             echo "$!" >> "${FAKE_T}/pids"; sleep 0.3
             printf 'LAUNCH_PID=%s\nCOURSE_NAME=hall\n' "$!" > "${d}/session.env" ;;
    *)       echo "no word of the manager" > "${d}/sim.log"; exit 1 ;;
esac
EOF2
# shellcheck disable=SC2016  # expanded in the fake
printf '#!/usr/bin/env bash\necho "STOP $*" >> "${FAKE_T}/calls"\n' > "${R}/scripts/stop_sim_session.sh"
chmod +x "${T}/bin/"* "${R}/scripts/"*.sh
D="${T}/run/sim_session_197"
PREPARE=":"   # a command that puts something into the emptied state folder before the run
run_scenarios() {  # run_scenarios "START RESULTS" ARGS...
    local starts="$1"; shift
    stop_fakes
    rm -rf "${D}" "${T}/pids"; : > "${T}/calls"; mkdir -p "${D}"
    "${PREPARE}"; PREPARE=":"
    RC=0
    OUT="$(PATH="${T}/bin:${PATH}" XDG_RUNTIME_DIR="${T}/run" FAKE_STARTS="${starts}" FAKE_ABORTED="${ABORTED}" \
        bash "${R}/scripts/run_scenario.sh" --domain 197 "$@" 2>&1)" || RC=$?
}

case_ "one scenario, the bringup aborted -> NOT RUN (exit 3), one start, no runner"
run_scenarios "aborted ready" scenario_a --fresh
expect_rc 3
expect_calls 1 START
expect_calls 0 RUNNER

case_ "--all, the bringup aborted once -> stopped, started again with the same options, both scenarios run"
run_scenarios "aborted ready" --all --fresh
expect_line "Nav2's bringup was aborted \(Failed to change state for node: bt_navigator.*Aborting bringup\.\): starting the session once more"
expect_calls 2 START
expect_calls 1 STOP
expect_calls 2 RUNNER
if [[ "$(grep '^START' "${T}/calls" | sort -u | wc -l)" == 1 ]]; then ok "the same options"; else bad "other options: $(cat "${T}/calls")"; fi
KEPT="$(find "${D}/scenarios" -maxdepth 1 -name 'aborted_start_*' 2>/dev/null || true)"
if [[ -n "${KEPT}" ]] && grep -q 'Aborting bringup' "${KEPT}/sim.log" \
        && [[ "$(cat "${KEPT}/stages.txt" "${KEPT}/checks.log" 2>/dev/null)" == $'start 1\nstart 1' ]]; then
    ok "the first start's sim.log, stages.txt and checks.log are kept in ${KEPT##*/}"
else
    bad "the first start's logs are not kept (${KEPT:-no aborted_start folder})"
fi
expect_line "the aborted start's logs are kept in ${D}/scenarios/aborted_start_"
expect_line "^  One session start was repeated: Nav2's bringup was aborted \\(.*Aborting bringup\\.\\); its logs: ${D}/scenarios/aborted_start_"

case_ "--all, the aborted start's logs cannot be copied -> said, and the session is started again all the same"
scenarios_is_a_file() { : > "${D}/scenarios"; }
PREPARE=scenarios_is_a_file
run_scenarios "aborted ready" --all --fresh
expect_calls 2 START
expect_calls 2 RUNNER
expect_line "WARNING: the aborted start's logs could not be copied to "
expect_line '^  One session start was repeated: .*; its logs could not be kept'

case_ "--all, a start refused early beside an earlier session's aborted sim.log -> not tried again, the old log stays"
old_aborted_log() { printf '%s\n' "${ABORTED}" > "${D}/sim.log"; touch -d '-10 minutes' "${D}/sim.log"; }
PREPARE=old_aborted_log
run_scenarios "refused ready" --all --fresh
expect_rc 3
expect_calls 1 START
expect_calls 0 STOP
expect_no "Nav2's bringup was aborted"
if [[ -f "${D}/sim.log" ]]; then ok "the old sim.log is still there"; else bad "the old sim.log is gone"; fi

case_ "--all, the bringup aborted twice -> no third start, every scenario NOT RUN, exit 3"
run_scenarios "aborted aborted ready" --all --fresh
expect_rc 3
expect_calls 2 START
expect_calls 0 RUNNER
expect_line 'scenario_a +NOT RUN'
expect_line 'scenario_b +NOT RUN +\(not started: no session\)'

case_ "--all, a start that failed for another reason -> not tried again, exit 3"
run_scenarios "other ready" --all --fresh
expect_rc 3
expect_calls 1 START
expect_calls 0 RUNNER
expect_no 'One session start was repeated'

echo
echo "test_nav2_bringup_start: ${PASSED} passed, ${FAILED} failed"
(( FAILED == 0 ))
