#!/usr/bin/env bash
# Test scripts/apply_px4_ros2_patch.sh in a temporary tree: a copy of the
# script, two small patches under the names it looks for, and a small git
# repository in place of the px4-ros2-interface-lib submodule.
#   - unpatched: "Applied <name>." for both patches, and both files are patched
#   - second run: "<name> is already applied." for both, nothing changes
#   - a patch that fits but cannot be written: exit 1, no "Applied" line, the
#     patch is named on stderr
#   - a patch that does not fit: exit 1, no "Applied" line, the file is unchanged
# The write is made to fail with a file size limit of 0 (ulimit -f): it stops
# root too, which a folder without write permission does not.
#
# Usage: bash scripts/tests/agent_tools/test_apply_px4_ros2_patch.sh   (exit 0 = all checks passed)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
SRC="${REPO_DIR}/scripts/apply_px4_ros2_patch.sh"
P1=px4-ros2-interface-lib-colcon-ignore.patch
P2=px4-ros2-interface-lib-arming-check-watchdog.patch

T="$(mktemp -d)"
trap 'rm -rf "${T}"' EXIT

PASSED=0; FAILED=0
ok()  { PASSED=$((PASSED + 1)); echo "  ok:   $*"; }
bad() { FAILED=$((FAILED + 1)); echo "  FAIL: $*"; }
eq()  { if [[ "$2" == "$3" ]]; then ok "$1"; else bad "$1: got '$2', expected '$3'"; fi; }   # eq DESC ACTUAL EXPECTED

# make_tree DIR: the first patch adds new.txt, the second changes old.txt.
make_tree() {
    LIB="$1/src/px4-ros2-interface-lib"
    mkdir -p "$1/scripts" "$1/patches" "${LIB}"
    cp "${SRC}" "$1/scripts/apply_px4_ros2_patch.sh"
    git init -q "${LIB}"
    echo "before" > "${LIB}/old.txt"
    git -C "${LIB}" add old.txt
    git -C "${LIB}" -c user.name=t -c user.email=t@t commit -qm init
    printf '%s\n' 'diff --git a/new.txt b/new.txt' 'new file mode 100644' '--- /dev/null' \
        '+++ b/new.txt' '@@ -0,0 +1 @@' '+added' > "$1/patches/${P1}"
    printf '%s\n' 'diff --git a/old.txt b/old.txt' '--- a/old.txt' '+++ b/old.txt' \
        '@@ -1 +1 @@' '-before' '+after' > "$1/patches/${P2}"
}
# run TREE: run the tree's script; OUT = stdout, ERR = stderr, RC = exit code.
run() {
    RC=0
    OUT="$(bash "$1/scripts/apply_px4_ros2_patch.sh" 2> "${T}/err")" || RC=$?
    ERR="$(cat "${T}/err")"
}
no_applied_line() { if grep -q '^Applied' <<< "${OUT}"; then bad "says Applied: ${OUT}"; else ok "no Applied line"; fi; }
names_on_stderr() { if grep -qF "$1" <<< "${ERR}"; then ok "stderr names $1"; else bad "stderr does not name $1: ${ERR}"; fi; }

echo "== unpatched: both patches are applied"
make_tree "${T}/a"
run "${T}/a"
eq "exit code" "${RC}" 0
eq "output" "${OUT}" "$(printf 'Applied %s.\n' "${P1}" "${P2}")"
eq "new.txt is added" "$(cat "${LIB}/new.txt" 2>&1)" "added"
eq "old.txt is changed" "$(cat "${LIB}/old.txt")" "after"

echo "== second run: already applied, nothing changes"
run "${T}/a"
eq "exit code" "${RC}" 0
eq "output" "${OUT}" "$(printf '%s is already applied.\n' "${P1}" "${P2}")"
eq "new.txt as before" "$(cat "${LIB}/new.txt" 2>&1)" "added"
eq "old.txt as before" "$(cat "${LIB}/old.txt")" "after"

echo "== a patch that fits but cannot be written"
# XFSZ ignored: git gets a write error, as on a full disk, and is not killed by the signal.
# The limit holds for the files of this test too, so stdout and stderr are read from two runs,
# each on a fresh tree.
make_tree "${T}/b"
RC=0
OUT="$(trap '' XFSZ; ulimit -f 0; bash "${T}/b/scripts/apply_px4_ros2_patch.sh" 2>/dev/null)" || RC=$?
eq "exit code" "${RC}" 1
no_applied_line
if [[ "$(cat "${LIB}/new.txt" 2>/dev/null || true)" == "added" ]]; then bad "the write did not fail"; else ok "the write did fail"; fi
make_tree "${T}/b2"
ERR="$(trap '' XFSZ; ulimit -f 0; bash "${T}/b2/scripts/apply_px4_ros2_patch.sh" 2>&1 >/dev/null)" || true
names_on_stderr "${P1}"

echo "== a patch that does not fit"
make_tree "${T}/c"
echo "something else" > "${LIB}/old.txt"
cp "${T}/c/patches/${P2}" "${T}/c/patches/${P1}"   # the first patch is the one that does not fit
run "${T}/c"
eq "exit code" "${RC}" 1
no_applied_line
names_on_stderr "${P1}"
eq "old.txt is unchanged" "$(cat "${LIB}/old.txt")" "something else"

echo
echo "test_apply_px4_ros2_patch: ${PASSED} passed, ${FAILED} failed"
(( FAILED == 0 ))
