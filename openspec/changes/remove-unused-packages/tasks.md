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
- [ ] 4.2 Archived after the removal is reviewed, with the main specs still valid.

## 5. Proof

- [ ] 5.1 Build and tests in the dev container, and the gate's own test, pass on the tree without the two packages.
