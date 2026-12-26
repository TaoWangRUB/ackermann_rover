#!/usr/bin/env bash
# Run the bring-up test of robot_bringup (src/robot_bringup/test/test_bringup_launch.py): the
# whole robot_bringup.launch.py with Gazebo (headless, warehouse world), RTAB-Map and Nav2, without
# PX4, checked by the test's verdict rules (the test file's header).
#
# Usage (from host, dev container running, robot_bringup built with its tests in this checkout):
#   ./scripts/run_bringup_test.sh               # evidence in log/bringup_test/<time>/
#   ./scripts/run_bringup_test.sh --out DIR     # evidence in DIR (a path on the host)
#
# Steps:
#   1. ./scripts/sim_doctor.sh --preflight: simulator_free and build_idle must be PASS (one
#      simulator at a time on this laptop; no build rewriting the install the test runs from).
#   2. The test with its opt-in (ROVER_BRINGUP_LAUNCH_TEST=1) in the dev container, through
#      `colcon test --packages-select robot_bringup` in the checkout this script is in: the main
#      checkout (/workspace), or a git worktree under it, on top of the main checkout's install
#      (.claude/skills/verify-rover/SKILL.md, step 3). The test sets its own ROS domain, localhost
#      discovery, no static peers and its own Gazebo partition.
#      The run carries a marker of its own (ROVER_BRINGUP_TEST_RUN=<id>, given to `dcomp exec`),
#      which every process it starts inherits.
#   3. The verdict from the test's result file (build/robot_bringup/test_results/robot_bringup/
#      test_bringup_launch.xunit.xml): every case of the test file (its `def test_...`) must be in
#      it and pass; only the test setting's case may be skipped, when the test setting is off.
#   4. The process list: what still carries this run's marker in its environment is named and
#      stopped (SIGINT, SIGTERM, SIGKILL), and the run is a FAIL. Nothing else is touched (not by
#      Gazebo partition or ROS domain: the dev container shares the host's processes).
#
# Evidence (DIR): preflight.txt, colcon_test.log (the test's output with every launched process's
# output), launch.log (launch's own log), test_bringup_launch.xunit.xml, verdict.txt,
# processes_after.txt.
#
# TEST SETTING, from the environment (not an option): ROVER_BRINGUP_TEST_STEP holds one more
# scripts/lib/session_wait.py step for the test, e.g. 'topic:^/no_such_topic$', to show how a
# wait that does not pass is reported.
#
# Exit code: 0 PASS, 1 FAIL, 3 NOT RUN (preflight not passed, the dev container not running, the
# test not built, the test refused to launch, wrong arguments).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null  # scripts/lib/dc.sh: dcomp, PROJECT_DIR, dc_worktree_main
source "${SCRIPT_DIR}/lib/dc.sh"
# Exec only: the host-side Tailscale resolution of dc.sh is for compose `up`.
export ROS_DDS_MODE=local

usage() { sed -n '2,/^set /{ /^#/s/^# \?//p }' "$0"; }
OUT=""
while (( $# )); do
    case "$1" in
        -h|--help) usage; exit 0 ;;
        --out)     [[ $# -ge 2 && -n "$2" ]] || { echo "ERROR: --out needs a directory" >&2; exit 3; }
                   OUT="$2"; shift 2 ;;
        --out=*)   OUT="${1#--out=}"; [[ -n "${OUT}" ]] || { echo "ERROR: --out needs a directory" >&2; exit 3; }
                   shift ;;
        *)         echo "ERROR: unknown argument: $1 (see --help)" >&2; exit 3 ;;
    esac
done

TEST_FILE="${PROJECT_DIR}/src/robot_bringup/test/test_bringup_launch.py"
RESULT="${PROJECT_DIR}/build/robot_bringup/test_results/robot_bringup/test_bringup_launch.xunit.xml"
OUT="${OUT:-${PROJECT_DIR}/log/bringup_test/$(date +%Y%m%d_%H%M%S)}"
mkdir -p "${OUT}"
OUT="$(cd "${OUT}" && pwd)"

log() { printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*"; }
not_run() {
    log "NOT RUN: $*"
    echo "NOT RUN: $*" > "${OUT}/verdict.txt"
    exit 3
}

# The test's isolation, read from the test file (it is set there, in one place).
GZ_PART="$(sed -n "s/^GZ_PARTITION = '\([^']*\)'$/\1/p" "${TEST_FILE}" 2>/dev/null | head -1)"
DOMAIN="$(sed -n "s/^ROS_DOMAIN = '\([0-9]*\)'$/\1/p" "${TEST_FILE}" 2>/dev/null | head -1)"
[[ -n "${GZ_PART}" && -n "${DOMAIN}" && "${DOMAIN}" != 0 ]] \
    || not_run "no GZ_PARTITION and ROS_DOMAIN (not 0) found in ${TEST_FILE}"

# ── 1. preflight ───────────────────────────────────────────────────────
"${SCRIPT_DIR}/sim_doctor.sh" --preflight > "${OUT}/preflight.txt" 2>&1 || true
for check in simulator_free build_idle; do
    line="$(grep -E "^[A-Z]+ +${check}:" "${OUT}/preflight.txt" | head -1 || true)"
    [[ "${line}" == PASS* ]] || not_run "preflight ${check} is not PASS: ${line:-no ${check} line (see ${OUT}/preflight.txt)}"
done
log "preflight: simulator_free and build_idle PASS"

# ── 2. the test in the container ───────────────────────────────────────
MAIN="$(dc_worktree_main)"
if [[ -z "${MAIN}" ]]; then
    CT_DIR="/workspace"
    SOURCE_OWN=""
else
    [[ "${PROJECT_DIR}" == "${MAIN}/"* ]] \
        || not_run "the worktree ${PROJECT_DIR} is not inside the main checkout ${MAIN} (the container sees only that, at /workspace)"
    CT_DIR="/workspace/${PROJECT_DIR#"${MAIN}/"}"
    SOURCE_OWN="source install/setup.bash;"
fi
dcomp exec -T ackermann_slam true >/dev/null 2>&1 \
    || not_run "the dev container (service ackermann_slam) is not running (AGENTS.md section 0)"
grep -qs 'test_bringup_launch' "${PROJECT_DIR}/build/robot_bringup/CTestTestfile.cmake" \
    || not_run "robot_bringup's test_bringup_launch is not built in ${PROJECT_DIR} (build robot_bringup there first: AGENTS.md section 1, in a worktree the skill's step 3)"

STEP_ENV=()
if [[ -n "${ROVER_BRINGUP_TEST_STEP:-}" ]]; then
    log "TEST SETTING: ROVER_BRINGUP_TEST_STEP ${ROVER_BRINGUP_TEST_STEP}"
    STEP_ENV=(-e "ROVER_BRINGUP_TEST_STEP=${ROVER_BRINGUP_TEST_STEP}")
fi
# The cases the result file must hold: the test file's own.
mapfile -t CASES < <(sed -n 's/^    def \(test_[A-Za-z0-9_]*\)(.*/\1/p' "${TEST_FILE}")
(( ${#CASES[@]} )) || not_run "no test case (def test_...) found in ${TEST_FILE}"
# This run's marker: the clean-up stops only processes that carry it.
RUN_ID="$(cat /proc/sys/kernel/random/uuid 2>/dev/null || echo "$(date +%s%N)-$$-${RANDOM}")"
rm -f "${RESULT}"
log "the test in the container (${CT_DIR}), ROS domain ${DOMAIN}, Gazebo partition ${GZ_PART}, run marker ROVER_BRINGUP_TEST_RUN=${RUN_ID}; output in ${OUT}/colcon_test.log"
rc=0
dcomp exec -T -e ROVER_BRINGUP_LAUNCH_TEST=1 -e "ROVER_BRINGUP_TEST_RUN=${RUN_ID}" "${STEP_ENV[@]+"${STEP_ENV[@]}"}" ackermann_slam bash -c "
    cd '${CT_DIR}' || exit 99
    source /opt/ros/\${ROS_DISTRO}/setup.bash; source /workspace/install/setup.bash; ${SOURCE_OWN}
    colcon test --packages-select robot_bringup --ctest-args -R '^test_bringup_launch\$' \
        --event-handlers console_direct+ --return-code-on-test-failure" \
    > "${OUT}/colcon_test.log" 2>&1 || rc=$?
log "colcon test ended (exit code ${rc})"

# launch's own log, in the container's home.
launch_dir="$(sed -n 's/.*All log files can be found below \([^ ]*\).*/\1/p' "${OUT}/colcon_test.log" | head -1)"
if [[ -n "${launch_dir}" ]]; then
    dcomp exec -T ackermann_slam cat "${launch_dir}/launch.log" > "${OUT}/launch.log" 2>/dev/null || true
fi

# ── 3. verdict ─────────────────────────────────────────────────────────
verdict=FAIL
reason="no result file ${RESULT} (the test did not finish: see ${OUT}/colcon_test.log)"
if [[ -f "${RESULT}" ]]; then
    cp "${RESULT}" "${OUT}/"
    verdict=""
    read -r verdict reason < <(python3 - "${RESULT}" "${ROVER_BRINGUP_TEST_STEP:-}" "${CASES[@]}" <<'PY'
import sys
import xml.etree.ElementTree as ET
STEP_CASE = 'test_6_test_setting_step'


def what_failed(msg):
    """The assertion's own first line, with the first FAIL or MISSING line after it."""
    lines = [ln for ln in msg.splitlines() if ln.strip()]
    i = next((k for k, ln in enumerate(lines) if ln.startswith('AssertionError')), None)
    if i is None:
        return lines[-1] if lines else ''
    head = lines[i].split(' : ', 1)[1] if ' : ' in lines[i] else lines[i].split(': ', 1)[-1]
    rest = lines[i + 1:]
    hit = next((ln for ln in rest if ln.startswith(('FAIL ', 'MISSING '))), None)
    if hit and hit not in head:
        head += ' ' + hit
    elif not hit and rest and head.endswith(':'):
        head += ' ' + rest[0]
    return head


step_set = bool(sys.argv[2])
expected = sys.argv[3:]
failed, skipped, refused, seen = [], [], [], {}
for c in ET.parse(sys.argv[1]).getroot().iter('testcase'):
    name = c.get('name')
    seen[name] = True
    for tag in ('failure', 'error'):
        for e in c.findall(tag):
            msg = (e.get('message') or e.text or '').strip()
            (refused if 'NOT LAUNCHED:' in msg else failed).append(f'{name}: {what_failed(msg) or tag}')
    if c.find('skipped') is not None:
        skipped.append(name)
missing = [n for n in expected if n not in seen]
bad_skips = [n for n in skipped if not (n == STEP_CASE and not step_set)]
passed = len(seen) - len(failed) - len(refused) - len(skipped)
if refused and not failed:
    print('NOT_RUN', 'the test refused to launch:', refused[0].split('NOT LAUNCHED:', 1)[1].strip())
elif failed:
    print('FAIL', f'{len(failed)} of {len(seen)} cases failed:', ' | '.join(failed))
elif missing:
    print('FAIL', 'cases of the test file missing from the result file:', ' '.join(missing))
elif bad_skips:
    print('FAIL', 'cases skipped although the opt-in was set:', ' '.join(bad_skips))
elif not seen:
    print('FAIL', 'the result file holds no test case')
elif skipped:
    print('PASS', f'{passed} cases passed, 1 skipped: the test setting is off')
else:
    print('PASS', f'{passed} cases passed')
PY
) || true
    if [[ -z "${verdict}" ]]; then
        verdict=FAIL; reason="the result file ${RESULT} could not be read"
    fi
fi
if [[ "${verdict}" == PASS && "${rc}" != 0 ]]; then
    verdict=FAIL; reason="the result file passes but colcon test ended with exit code ${rc}"
fi

# ── 4. what the test left ──────────────────────────────────────────────
# Processes that carry exactly this run's marker in their environment (this script does not).
own_pids() {
    local f pid
    for f in /proc/[0-9]*/environ; do
        pid="${f#/proc/}"; pid="${pid%/environ}"
        [[ "${pid}" != "$$" && "${pid}" != "${BASHPID}" ]] || continue
        if grep -qsz -x -e "ROVER_BRINGUP_TEST_RUN=${RUN_ID}" "${f}" 2>/dev/null; then
            echo "${pid}"
        fi
    done
}
describe() { local p; for p in "$@"; do printf '%s %s\n' "${p}" "$(tr '\0' ' ' < "/proc/${p}/cmdline" 2>/dev/null | cut -c1-160)"; done; }
left="$(own_pids)"
if [[ -n "${left}" ]]; then
    log "left by the test (stopped now):"
    # shellcheck disable=SC2086  # one argument per pid
    describe ${left} | tee "${OUT}/left_by_test.txt"
    for sig in INT TERM KILL; do
        pids="$(own_pids)"
        [[ -n "${pids}" ]] || break
        # shellcheck disable=SC2086
        kill -s "${sig}" ${pids} 2>/dev/null || true
        sleep 5
    done
    if [[ "${verdict}" != FAIL ]]; then
        verdict=FAIL; reason="processes of the test were left (${OUT}/left_by_test.txt)"
    else
        reason+="; processes of the test were left (${OUT}/left_by_test.txt)"
    fi
fi
# Fast DDS segments of processes that ended without freeing them (as stop_sim_session.sh).
# shellcheck disable=SC2016  # expanded in the container
dcomp exec -T ackermann_slam bash -c 'source /opt/ros/${ROS_DISTRO}/setup.bash; fastdds shm clean' >/dev/null 2>&1 || true
still="$(own_pids)"
{
    echo "processes with ROVER_BRINGUP_TEST_RUN=${RUN_ID} (this run's marker) in their environment, $(date -Is):"
    # shellcheck disable=SC2086
    if [[ -n "${still}" ]]; then describe ${still}; else echo "none"; fi
    echo
    echo "gz sim command lines:"
    pgrep -af '(^|/| )gz sim' | grep -v pgrep || echo "none"
} > "${OUT}/processes_after.txt"
if [[ -n "${still}" ]]; then
    verdict=FAIL; reason+="; still running after SIGKILL: ${still//$'\n'/ }"
fi

[[ "${verdict}" == NOT_RUN ]] && verdict="NOT RUN"
echo "${verdict}: ${reason}" > "${OUT}/verdict.txt"
log "${verdict}: ${reason}"
log "evidence: ${OUT}"
case "${verdict}" in
    PASS) exit 0 ;;
    "NOT RUN") exit 3 ;;
    *) exit 1 ;;
esac
