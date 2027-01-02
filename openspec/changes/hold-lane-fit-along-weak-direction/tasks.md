# Hold a lane fit along its weak direction: task tracker

Evidence files are in `artifacts/ai/all-open-0102/wp7/` (not in git). "Before" is ec434e1.

## 1. Rule
- [x] 1.1 `lane_acquire`: when no fit of the search is within the limits, a fit refused for its correction alone goes back to the prior along its weakest direction, on both conditions (covariance, rise of the robust cost); covariance widened along it by at least the weak prior's sigma; header comment.
- [x] 1.2 `lane_marking`: `only_correction` in the fit's result (points, share and RMS pass); `max_rounds` 0 evaluates a pose without a step (the node's parameter stays at least 1).
- [x] 1.3 `lane_marking_localizer`: `held=0|1` in the status after `acquire`, and as the last field of a frame's line in the dump; header comment. Readers checked: `course_localizer` looks keys up by name (`test_course_localizer_start` sends the new key), `study_lane_start` reads a dump with and without the field alike (`after2.txt`); the node started alone sends the key (`after2.txt`). Nothing else in the repository reads either.

## 2. Tests
- [x] 2.1 The recorded order of accepted and refused frames through the position tracker: five refused frames take the confirmation back (`TheRecordedStopLosesTheConfirmationOnTheStreak`).
- [x] 2.2 The stop with a right estimate stays confirmed; the same stop with the estimate 0.25 and 0.30 m ahead is refused and loses the confirmation after five frames; a fit that also fails the share is not taken. On the sources before, the first fails; on the rule with the covariance condition alone, the second fails; all pass now (`new_tests_old_r1_new.txt`).
- [x] 2.3 A carried rover whose lines fix along, and a rover that drives without an accepted pose or without a line, lose the confirmation as before. These do not reach the new rule (comments in `test_lane_acquire.cpp`).
- [x] 2.4 colcon test `course_map`: 350 tests, 0 failures (343 before), no name lost (`test_after_round3.txt`, `names_compare.txt`, `names_compare_round3.txt`).
- [x] 2.5 The same stop with the estimate 0.05 m off across is refused (`AnEstimateOffAcrossAtTheSameStopIsNotHeld`): fails with the chi-square condition taken out, passes with it (`new_test_chi.txt`).

## 3. Measured offline (numbers in proposal.md)
- [x] 3.1 140 views round the stop with the estimate from 0.40 m behind to 0.40 m ahead (`rise.txt`), the four stop drives and the eleven carried, sliding and wrong-start drives (`final_floor.txt`), wheels that turn while the rover stands (`spin_floor.txt`), frames accepted against the error along on both lanes (`errors_floor.txt`), the start study (`study_*_final.txt`: search rates the same; in one replay, a rover carried to the lane 4 m across, one more frame is accepted and the confirmation is lost at the same time).
- [x] 3.2 What the rule leaves: the single fit at the same stop (`single_fit_final.txt`).

## 4. Simulator
- [ ] 4.1 The mapping drive with its original stop (`loop/backward` s 2.0) and a lane frame dump: every sample confirmed, no abort with 91. At the stop: `mode`, `held`, `corr_along_m`, `sigma_along_m`. Five or more frames in a row that are held or refused there, with the state still confirmed, show that the code before would have lost it; with fewer the rule acted and that is not shown; with `held=0` throughout the run does not show the rule.
- [ ] 4.2 `lane_keep_lap` with the real-time factor capped at 0.20 (add-sim-speed-rate-drive 5.3d), status topics recorded. That this rule cures that loss is not shown: the failing lap stood at `start`, where the search is not refused in 300 rendered views, before and after (`start_stop_view.txt`); the single fit was not tried. Read the reason in `/course_localizer/status` at a loss, and `mode` and `held` while the rover stands. A PASS alone does not show that the rule was the cure.
- [ ] 4.3 `lane_keep_lap` at normal speed: PASS as before; number of frames with `held=1`.
- [ ] 4.4 The carried case `start_blind` of add-global-course-start 2.11, one run with the status topics recorded beside it (`sim_runs.md`, run C): the confirmation is taken back after about 1.7 m, as on 2026-12-29 (1.70 m); the number of frames with `held=1` before the loss.
  - The offline drive `start_blind` does not stand for it: it turns the rover on the spot at (-2.3, -2.2) and is never confirmed. In the simulator the rover stands in the other lane, at (0, -1.8), 180 degrees, and is confirmed after 1.5 s.
  - The other three cases are closed on the offline comparison, before and after the change (`review_calc/q6.txt`), not by a simulator run: `start_one_a` is identical in all 100 frames (lost after 1.39 m); `cross_half_metre` is refused in 20 of 20 views before and after; `opposite` is identical up to the first loss (1.33 m), one frame is held later, and the later losses come in the same frames.

## 5. Rover
- [ ] 5.1 A stop before a turn with a course laid out: the position stays confirmed; `held`, `mode` and the node's time per frame.
