# Remove the unused notifier configuration: task tracker

## 1. File

- [x] 1.1 `control_center/config/notifier.yaml` is deleted. A search of the repository and of the
  deployment repository shows that nothing opens it.

## 2. Specs

- [x] 2.1 The deltas for `control-center` and `host-deployment` are written;
  `openspec validate remove-unused-notifier-config --strict` passes.

## 3. Proof

- [x] 3.1 The Control Center's Python tests and page tests pass with the file deleted.
  - 2027-01-02: 538 Python tests and 409 page tests pass, with the same Python test names and
    outcomes as with the file there. Run on the laptop (Python 3.12), not in the image.
- [x] 3.2 The Control Center image is rebuilt and the page is loaded from it, with a screenshot. No
  command is sent from the page.
  - 2027-01-02: the image was rebuilt on the laptop from this branch's `control_center/` (its
    `config/` holds `control_center.yaml` and `mosquitto.conf`), the container was started from
    it and the page answered 200. The screenshot, taken with headless Chrome, shows the Control
    Center page with its panels (drive readiness, ego view, alerts, vehicle, cameras, drive
    modes) waiting for a rover, since no simulator session ran. The container's start log has no
    line with "notifier", no traceback and no error; its one 404 is the favicon. Nothing was
    clicked. Evidence: `artifacts/ai/all-open-0102/sim1/2_cc_*`.

## 4. Archive

- [x] 4.1 Archived after review, with the main specs still valid, and before `add-appliance-mode`
  is archived. Both changes modify the requirement "Master configuration (control_center.yaml)",
  and archiving replaces a requirement whole: this change's text was written against today's
  main spec, so archived after `add-appliance-mode` it would take that change's `dashboard.hosts`,
  `rovers`, `ekf_origin` and two scenarios out again. `openspec validate` does not notice this.
  2027-01-02: archived with `openspec archive`, after the review of pull request 55 and with
  `add-appliance-mode` still active; the deltas changed four requirements and removed one, and
  `openspec validate --all --strict` passes after it (24 items).
