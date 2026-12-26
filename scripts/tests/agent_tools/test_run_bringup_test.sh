#!/usr/bin/env bash
# Test scripts/run_bringup_test.sh without the dev container and without a simulator: a copy of
# the script in a temporary tree with a fake scripts/lib/dc.sh (dcomp writes a result file chosen
# by the case instead of running the test), a fake scripts/sim_doctor.sh (prints the preflight
# lines of the case) and a test file with a Gazebo partition and ROS domain of this test's own and
# three cases. Covers the arguments, every NOT RUN path, the verdict from the result file, the
# clean-up of a process that carries the run's marker (a sleep the fake dcomp starts with the
# ROVER_BRINGUP_TEST_RUN value the script gave it, stopped by the script) and that processes
# without the marker are left alone, whatever their partition or domain.
#
# Usage: bash scripts/tests/agent_tools/test_run_bringup_test.sh   (exit 0 = all checks passed)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"

T="$(mktemp -d)"
PART="run_bringup_test_selftest_$$"
# The fake test file's domain: not 80 (the real test's), not 0 (the rover's).
FAKE_DOMAIN=197
SLEEP_PIDS=()
cleanup() {
    local p
    for p in "${SLEEP_PIDS[@]+"${SLEEP_PIDS[@]}"}"; do kill "${p}" 2>/dev/null || true; done
    [[ ! -s "${T}/left.pid" ]] || kill "$(cat "${T}/left.pid")" 2>/dev/null || true
    rm -rf "${T}"
}
trap cleanup EXIT

# ── the tree ───────────────────────────────────────────────────────────
mkdir -p "${T}/scripts/lib" "${T}/src/robot_bringup/test" "${T}/build/robot_bringup"
cp "${REPO_DIR}/scripts/run_bringup_test.sh" "${T}/scripts/"
cat > "${T}/scripts/lib/dc.sh" <<'EOF'
# Fake dc.sh: PROJECT_DIR is the temporary tree; dcomp logs its arguments. `exec -T ackermann_slam
# true` (is the container running?) fails with FAKE_CT_DOWN set. For the test run it writes
# FAKE_XML to the result file and, with FAKE_LEAVE set, starts a sleep that carries the
# ROVER_BRINGUP_TEST_RUN value it was given (its pid in FAKE_LEAVE), as a process of the run would.
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
dc_worktree_main() { printf '%s' "${FAKE_MAIN:-}"; }
dcomp() {
    echo "dcomp $*" >> "${FAKE_LOG}"
    if [[ "$*" == "exec -T ackermann_slam true" ]]; then
        [[ -z "${FAKE_CT_DOWN:-}" ]] || return 1
        return 0
    fi
    if [[ "$*" == *"colcon test"* ]]; then
        local d="${PROJECT_DIR}/build/robot_bringup/test_results/robot_bringup" a marker=""
        for a in "$@"; do [[ "${a}" != ROVER_BRINGUP_TEST_RUN=* ]] || marker="${a}"; done
        if [[ -n "${FAKE_LEAVE:-}" && -n "${marker}" ]]; then
            env "${marker}" sleep 300 </dev/null >/dev/null 2>&1 &
            echo "$!" > "${FAKE_LEAVE}"
        fi
        mkdir -p "${d}"
        [[ -z "${FAKE_XML:-}" ]] || printf '%s\n' "${FAKE_XML}" > "${d}/test_bringup_launch.xunit.xml"
        return "${FAKE_RC:-0}"
    fi
    return 0
}
EOF
cat > "${T}/scripts/sim_doctor.sh" <<'EOF'
#!/usr/bin/env bash
echo "sim_doctor $*" >> "${FAKE_LOG}"
printf '%s\n' "${FAKE_PREFLIGHT}"
EOF
chmod +x "${T}/scripts/sim_doctor.sh" "${T}/scripts/run_bringup_test.sh"
write_test_file() {   # $1 domain
    printf '%s\n' "ROS_DOMAIN = '$1'" "GZ_PARTITION = '${PART}'" \
        'class TestBringup:' '    def test_1_clock(self):' '        pass' \
        '    def test_6_test_setting_step(self):' '        pass' \
        'class TestAfterShutdown:' '    def test_exit_codes(self, proc_info):' '        pass' \
        > "${T}/src/robot_bringup/test/test_bringup_launch.py"
}
write_test_file "${FAKE_DOMAIN}"
built()   { echo 'add_test(test_bringup_launch "python3")' > "${T}/build/robot_bringup/CTestTestfile.cmake"; }
unbuilt() { rm -f "${T}/build/robot_bringup/CTestTestfile.cmake"; }

PASS_LINES=$'PASS  simulator_free: no SIM_SESSION process\nPASS  build_idle: no colcon process (none)'
xml() {   # testcase elements -> a result file
    printf '<?xml version="1.0"?><testsuites><testsuite name="t">%s</testsuite></testsuites>' "$*"
}
CASES_OK="<testcase name=\"test_1_clock\"/><testcase name=\"test_exit_codes\"/><testcase name=\"test_6_test_setting_step\"><skipped message=\"not set\"/></testcase>"

N=0; FAILS=0
# run CASE EXPECTED_RC [ARGS...]: runs the copy; output in ${T}/out.txt
run() {
    local name="$1" want="$2"; shift 2
    N=$((N + 1))
    : > "${T}/fake.log"
    rm -rf "${T}/ev"
    local rc=0
    FAKE_LOG="${T}/fake.log" "${T}/scripts/run_bringup_test.sh" --out "${T}/ev" "$@" > "${T}/out.txt" 2>&1 || rc=$?
    if [[ "${rc}" != "${want}" ]]; then
        echo "FAIL ${name}: exit ${rc}, expected ${want}"; sed 's/^/    /' "${T}/out.txt"; FAILS=$((FAILS + 1))
        return 1
    fi
    echo "ok   ${name} (exit ${rc})"
}
expect() {   # expect NAME FILE REGEX
    if ! grep -qE "$3" "$2"; then
        echo "FAIL $1: no /$3/ in $2:"; sed 's/^/    /' "$2" 2>/dev/null || true; FAILS=$((FAILS + 1))
    fi
}
expect_not() {   # expect_not NAME FILE REGEX
    if grep -qE "$3" "$2"; then
        echo "FAIL $1: /$3/ in $2"; FAILS=$((FAILS + 1))
    fi
}

export FAKE_PREFLIGHT="${PASS_LINES}" FAKE_XML="" FAKE_RC=0 FAKE_MAIN=""

echo "== arguments"
run help 0 --help || true
expect help "${T}/out.txt" 'Exit code: 0 PASS, 1 FAIL, 3 NOT RUN'
run unknown_argument 3 --bogus || true
expect unknown_argument "${T}/out.txt" 'unknown argument: --bogus'
N=$((N + 1)); rc=0
FAKE_LOG="${T}/fake.log" "${T}/scripts/run_bringup_test.sh" --out > "${T}/out.txt" 2>&1 || rc=$?
if [[ "${rc}" == 3 ]] && grep -q -- '--out needs a directory' "${T}/out.txt"; then echo "ok   out_without_value (exit 3)"
else echo "FAIL out_without_value: exit ${rc}"; FAILS=$((FAILS + 1)); fi

echo "== NOT RUN paths: nothing runs in the container"
built
FAKE_PREFLIGHT=$'FAIL  simulator_free: sim_session_78 runs (owner user)\nPASS  build_idle: no colcon process (none)' \
    run simulator_busy 3 || true
expect simulator_busy "${T}/ev/verdict.txt" '^NOT RUN: preflight simulator_free is not PASS: FAIL  simulator_free: sim_session_78 runs'
expect_not simulator_busy "${T}/fake.log" '^dcomp'
FAKE_PREFLIGHT=$'PASS  simulator_free: free\nWARN  build_idle: colcon test (pid 1) in /x' run build_warn 3 || true
expect build_warn "${T}/ev/verdict.txt" '^NOT RUN: preflight build_idle is not PASS: WARN'
expect_not build_warn "${T}/fake.log" '^dcomp'
FAKE_PREFLIGHT='garbage' run no_preflight_lines 3 || true
expect no_preflight_lines "${T}/ev/verdict.txt" 'no simulator_free line'
unbuilt
run not_built 3 || true
expect not_built "${T}/ev/verdict.txt" 'test_bringup_launch is not built'
expect_not not_built "${T}/fake.log" 'colcon test'
built
FAKE_MAIN="/somewhere/else" run worktree_outside_main 3 || true
expect worktree_outside_main "${T}/ev/verdict.txt" 'is not inside the main checkout'
FAKE_CT_DOWN=1 run container_down 3 || true
expect container_down "${T}/ev/verdict.txt" '^NOT RUN: the dev container \(service ackermann_slam\) is not running'
expect container_down "${T}/fake.log" '^dcomp exec -T ackermann_slam true$'
expect_not container_down "${T}/fake.log" 'colcon test'
write_test_file 0
run domain_zero 3 || true
expect domain_zero "${T}/ev/verdict.txt" 'ROS_DOMAIN \(not 0\)'
write_test_file "${FAKE_DOMAIN}"
FAKE_XML="$(xml '<testcase name="test_0_isolation"><failure message="NOT LAUNCHED: a Gazebo simulation already runs: pid 5"/></testcase>')" \
    run refused_by_test 3 || true
expect refused_by_test "${T}/ev/verdict.txt" '^NOT RUN: the test refused to launch: a Gazebo simulation already runs: pid 5'

echo "== the test run: opt-in, TEST SETTING, checkout path"
FAKE_XML="$(xml "${CASES_OK}")" run pass 0 || true
expect pass "${T}/ev/verdict.txt" '^PASS: 2 cases passed, 1 skipped: the test setting is off$'
expect pass "${T}/fake.log" '^sim_doctor --preflight$'
expect pass "${T}/fake.log" "^dcomp exec -T -e ROVER_BRINGUP_LAUNCH_TEST=1 -e ROVER_BRINGUP_TEST_RUN=[0-9a-f-]+ ackermann_slam bash -c"
expect pass "${T}/fake.log" "cd '/workspace' "
expect_not pass "${T}/fake.log" 'source install/setup.bash'
expect pass "${T}/fake.log" "colcon test --packages-select robot_bringup --ctest-args -R '\^test_bringup_launch\\$'"
FAKE_MAIN="$(dirname "${T}")" FAKE_XML="$(xml "${CASES_OK}")" run worktree 0 || true
expect worktree "${T}/fake.log" "cd '/workspace/$(basename "${T}")' "
expect worktree "${T}/fake.log" 'source install/setup.bash'
ROVER_BRINGUP_TEST_STEP='topic:^/no such$' FAKE_XML="$(xml '<testcase name="test_1_clock"/><testcase name="test_6_test_setting_step"><failure message="TEST SETTING ROVER_BRINGUP_TEST_STEP step topic:^/no such$: FAIL topic:^/no such$: no topic matches"/></testcase>')" \
    run test_step 1 || true
expect test_step "${T}/fake.log" '-e ROVER_BRINGUP_TEST_STEP=topic:\^/no such\$ ackermann_slam'
expect test_step "${T}/ev/verdict.txt" '^FAIL: 1 of 2 cases failed: test_6_test_setting_step: TEST SETTING ROVER_BRINGUP_TEST_STEP'
# As the test writes it: traceback, the assertion with its message, and session_wait's NODES dump
# last. The verdict names the step and its FAIL line, not the dump.
STEP_MSG='Traceback (most recent call last):&#10;  File "t.py", line 412, in test_6_test_setting_step&#10;    self.assertTrue(ok, msg)&#10;AssertionError: False is not true : TEST SETTING ROVER_BRINGUP_TEST_STEP step topic:^/no_such_topic$:&#10;FAIL topic:^/no_such_topic$: no topic matches ^/no_such_topic$&#10;NODES /behavior_server /bt_navigator /rtabmap&#10;'
ROVER_BRINGUP_TEST_STEP='topic:^/no_such_topic$' FAKE_XML="$(xml "<testcase name=\"test_1_clock\"/><testcase name=\"test_6_test_setting_step\"><failure message='${STEP_MSG}'/></testcase><testcase name=\"test_exit_codes\"/>")" \
    run what_failed 1 || true
expect what_failed "${T}/ev/verdict.txt" '^FAIL: 1 of 3 cases failed: test_6_test_setting_step: TEST SETTING ROVER_BRINGUP_TEST_STEP step topic:\^/no_such_topic\$: FAIL topic:\^/no_such_topic\$: no topic matches'
expect_not what_failed "${T}/ev/verdict.txt" 'NODES|Traceback|is not true'

echo "== verdicts from the result file"
FAKE_XML="$(xml '<testcase name="test_5_cmd_vel_chain"><failure message="AssertionError: [1] is not false : V5 after 60 s:&#10;/cmd_vel: no subscriber"/></testcase><testcase name="test_1_clock"/>')" \
    run failure 1 || true
expect failure "${T}/ev/verdict.txt" '^FAIL: 1 of 2 cases failed: test_5_cmd_vel_chain: V5 after 60 s: /cmd_vel: no subscriber$'
FAKE_XML="$(xml '<testcase name="test_1_clock"/><testcase name="test_6_test_setting_step"><skipped message="not set"/></testcase>')" \
    run case_missing 1 || true
expect case_missing "${T}/ev/verdict.txt" '^FAIL: cases of the test file missing from the result file: test_exit_codes$'
FAKE_XML="$(xml '<testcase name="test_1_clock"><skipped message="opt-in only"/></testcase><testcase name="test_6_test_setting_step"><skipped message="not set"/></testcase><testcase name="test_exit_codes"/>')" \
    run skipped_with_opt_in 1 || true
expect skipped_with_opt_in "${T}/ev/verdict.txt" '^FAIL: cases skipped although the opt-in was set: test_1_clock'
ROVER_BRINGUP_TEST_STEP='topic:^/x$' FAKE_XML="$(xml "${CASES_OK}")" run step_skipped_although_set 1 || true
expect step_skipped_although_set "${T}/ev/verdict.txt" 'skipped although the opt-in was set: test_6_test_setting_step'
FAKE_XML="" run no_result_file 1 || true
expect no_result_file "${T}/ev/verdict.txt" '^FAIL: no result file'
FAKE_XML='<not xml' run broken_result_file 1 || true
expect broken_result_file "${T}/ev/verdict.txt" 'could not be read'
FAKE_RC=1 FAKE_XML="$(xml "${CASES_OK}")" run colcon_failed 1 || true
expect colcon_failed "${T}/ev/verdict.txt" 'colcon test ended with exit code 1'

echo "== a process with the run's marker: named, stopped, FAIL"
FAKE_LEAVE="${T}/left.pid" FAKE_XML="$(xml "${CASES_OK}")" run leftover 1 || true
LEFT_PID="$(cat "${T}/left.pid" 2>/dev/null || true)"
if [[ -z "${LEFT_PID}" ]]; then
    echo "FAIL leftover: the fake dcomp got no ROVER_BRINGUP_TEST_RUN marker"; FAILS=$((FAILS + 1))
else
    expect leftover "${T}/ev/verdict.txt" 'processes of the test were left'
    expect leftover "${T}/ev/left_by_test.txt" "^${LEFT_PID} sleep 300"
    expect leftover "${T}/ev/processes_after.txt" '^none$'
    sleep 0.2
    if [[ "$(ps -o stat= -p "${LEFT_PID}" 2>/dev/null)" != Z* ]] && kill -0 "${LEFT_PID}" 2>/dev/null; then
        echo "FAIL leftover: pid ${LEFT_PID} still runs"; FAILS=$((FAILS + 1))
        kill "${LEFT_PID}" 2>/dev/null || true
    fi
fi
rm -f "${T}/left.pid"

echo "== processes without the run's marker are not touched (test partition, domain 80, another run)"
env GZ_PARTITION="${PART}" sleep 300 </dev/null >/dev/null 2>&1 &
SLEEP_PIDS+=("$!")
env ROS_DOMAIN_ID=80 GZ_PARTITION=rover_bringup_test sleep 300 </dev/null >/dev/null 2>&1 &
SLEEP_PIDS+=("$!")
env ROVER_BRINGUP_TEST_RUN=another-run sleep 300 </dev/null >/dev/null 2>&1 &
SLEEP_PIDS+=("$!")
sleep 0.3
FAKE_XML="$(xml "${CASES_OK}")" run not_ours 0 || true
expect not_ours "${T}/ev/processes_after.txt" '^none$'
[[ ! -e "${T}/ev/left_by_test.txt" ]] || { echo "FAIL not_ours: left_by_test.txt written"; FAILS=$((FAILS + 1)); }
for p in "${SLEEP_PIDS[@]}"; do
    kill -0 "${p}" 2>/dev/null || { echo "FAIL not_ours: pid ${p} was stopped"; FAILS=$((FAILS + 1)); }
    kill "${p}" 2>/dev/null || true
    wait "${p}" 2>/dev/null || true
done
SLEEP_PIDS=()

echo
if (( FAILS )); then
    echo "test_run_bringup_test: ${FAILS} check(s) failed (${N} runs)"
    exit 1
fi
echo "test_run_bringup_test: all checks passed (${N} runs)"
