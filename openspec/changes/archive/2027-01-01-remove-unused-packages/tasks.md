# Remove unused packages: task tracker

## 1. Removal

- [x] 1.1 `src/ackermann_control` and `src/safety` removed.

## 2. CI and gate

- [x] 2.1 `.github/workflows/`: the two packages are no longer built, linted or tested.
- [x] 2.2 `scripts/verify_agent_work.sh` and `scripts/tests/agent_tools/test_verify_agent_work.sh` no longer name them.

## 3. Documents

- [x] 3.1 No document or agent instruction in the tree names the two packages or their files as existing.

## 4. Specs

- [x] 4.1 The delta that removes the `ackermann-control` requirement, and `openspec/specs/safety/` deleted by hand; `openspec validate remove-unused-packages --strict` passes.
- [x] 4.2 Archived after the removal is reviewed, with the main specs still valid.

## 5. Proof

- [x] 5.1 Build and tests in the dev container, and the gate's own test, pass on the tree without the two packages.
  - 2027-01-01, on 62a1f11 in the dev container, measured once (`scripts/verify_agent_work.sh`; its patch step
    stood in for, because the VINS-Fusion submodule of that laptop holds local commits): the build passes with the
    build products of the two packages deleted first. The package tests show no new test name and no new failure
    against `main` 137a501; two failures that `main` already has stay: the lint tests of `px4_bringup` (27
    findings, all in `scripts/px4_mavlink_vpe.py`; 282 before, the rest went with the removed Python nodes) and
    `test_session_wait.py::test_missing_nodes_are_named` of `driving_scenarios`. The owner accepted that bar for
    this merge. The simulator session starts (7 stages, 93 s) and the doctor shows no FAIL (real-time factor
    0.58). The gate's own test: 142 passed, 0 failed. Not tested on the rover.
