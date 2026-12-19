#!/usr/bin/env python3
"""Verdicts of the relist proof (relist_proof.sh): an open Control Center page
follows a changed rover list without a reload, and the switch sends nothing.

    python3 scripts/tests/rover_cc/relist_proof_verdicts.py EVIDENCE_DIR

Reads only the evidence files: rovers_poll.jsonl (host curl of /api/rovers
every 0.5 s), dom.jsonl (DOM reading every 1 s), mode_log.json (mode changes
timed in the page), network.jsonl (CDP), marks.json, stack_p*/records/*.jsonl
(the witness on the shared broker and the fake rovers), and, when present,
npm_test_before.txt / npm_test_after.txt / pytest.txt in EVIDENCE_DIR or its
parent. The rules are the lead's, fixed before the run; a check that cannot
run is INCONCLUSIVE, never PASS. Writes verdicts.txt; exit 0 only if every
verdict is PASS.
"""
import json
import re
import sys
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

EVID = Path(sys.argv[1])
DEADLINE_MS = 13000
PROBE_TOPIC = "rover/probe/cmd/witness_probe"
results = []


def verdict(name, state, detail):
    results.append((name, state, detail))


def load_jsonl(path):
    if not path.exists():
        return None
    out = []
    for line in path.read_text().splitlines():
        line = line.strip()
        if line:
            try:
                out.append(json.loads(line))
            except json.JSONDecodeError:
                pass
    return out


marks = json.loads((EVID / "marks.json").read_text()) if (EVID / "marks.json").exists() else {}
poll = load_jsonl(EVID / "rovers_poll.jsonl") or []
dom = [d for d in (load_jsonl(EVID / "dom.jsonl") or []) if "error" not in d]
net = load_jsonl(EVID / "network.jsonl") or []
mode_log = json.loads((EVID / "mode_log.json").read_text()) if (EVID / "mode_log.json").exists() else None


def parsed(body):
    try:
        a = json.loads(body)
    except (TypeError, ValueError):
        return None
    if not isinstance(a, dict) or not isinstance(a.get("multi"), bool):
        return None
    return (a["multi"], tuple(r.get("id") for r in a.get("rovers", [])))


EXPECT = {
    "p2": (True, ("alfa",)),
    "p3": (True, ("alfa", "bravo")),
    "p4": (True, ("alfa",)),
    "p5": (False, ()),
}


def first_answer(phase):
    """Host time (ms) of the first /api/rovers answer of the phase's list."""
    since = marks.get(f"{phase}_change")
    if since is None:
        return None
    for p in poll:
        if p["t"] >= since and p.get("http") == "200" and parsed(p.get("body")) == EXPECT[phase]:
            return p["t"]
    return None


def phase_end(phase):
    order = ["p1", "p2", "p3", "p4", "p5"]
    nxt = order[order.index(phase) + 1] if phase != "p5" else None
    return marks.get(f"{nxt}_change") if nxt else marks.get("p5_down_start", 1e18)


def navigations(start, end):
    """Main-frame document navigations (and Document requests) in [start, end)."""
    out = []
    for e in net:
        if e["kind"] == "frame-navigated" and e.get("parentId") is None and start <= e["t"] < end:
            out.append(("frame-navigated", e["t"], e["url"]))
        if e["kind"] == "request" and e.get("type") == "Document" and start <= e.get("wallMs", e["t"]) < end:
            out.append(("document-request", e.get("wallMs"), e["url"]))
    return out


def switch_check(name, phase, ok_fn, describe):
    answer = first_answer(phase)
    start = marks.get(f"{phase}_change")
    if answer is None or start is None:
        verdict(name, "INCONCLUSIVE", f"no host record of the {phase} list answering on /api/rovers")
        return None
    samples = [d for d in dom if d["t"] >= answer]
    if not samples or samples[0]["t"] - answer > 2000:
        verdict(name, "INCONCLUSIVE", f"no DOM reading right after the {phase} list answered")
        return None
    hit = next((d for d in samples if ok_fn(d)), None)
    navs = navigations(start, phase_end(phase))
    if hit is None or hit["t"] - answer > DEADLINE_MS:
        last = [d for d in samples if d["t"] <= answer + DEADLINE_MS][-1:]
        verdict(name, "FAIL", f"{describe} not seen within {DEADLINE_MS} ms of the list answering at {answer}; "
                f"last reading {json.dumps(last)}")
        return None
    if navs:
        verdict(name, "FAIL", f"{describe} after {hit['t'] - answer} ms, but document navigations in the phase: {navs}")
        return None
    first_change = None
    if mode_log:
        first_change = next((m for m in mode_log if m["t"] >= answer and ok_fn(m)), None)
    exact = f", page-timed change {first_change['t'] - answer} ms" if first_change else ""
    verdict(name, "PASS", f"{describe} in the 1 s reading {hit['t'] - answer} ms after /api/rovers answered the new list"
            f"{exact}; no document navigation in the phase ({start}..{phase_end(phase)})")
    return hit


# The first load is the only document navigation of the whole run.
all_navs = navigations(0, 1e18)
frames = [n for n in all_navs if n[0] == "frame-navigated"]
verdict("V0 one page", "PASS" if len(frames) == 1 else "FAIL",
        f"main-frame navigations over the whole run (1 = only the first load): {all_navs}")

switch_check("V1 single -> multi [alfa]", "p2",
             lambda d: d.get("bar") and d.get("chips") == ["Alfa"], "bar with chip Alfa")
switch_check("V2 [alfa] -> [alfa, bravo], Alfa stays selected", "p3",
             lambda d: d.get("chips") == ["Alfa", "Bravo"] and d.get("selectedChip") == ["Alfa"]
             and d.get("roverVital") == "Alfa" and "rover=alfa" in (d.get("search") or ""),
             "chips Alfa, Bravo with Alfa selected (status bar Alfa, ?rover=alfa)")
switch_check("V3 bravo selected, [alfa, bravo] -> [alfa]", "p4",
             lambda d: d.get("chips") == ["Alfa"] and d.get("noRoverChosen") and not d.get("roverVital"),
             "Bravo chip gone and 'No rover chosen'")
switch_check("V4 multi -> single", "p5",
             lambda d: not d.get("bar") and d.get("driveCard") and not d.get("cannotReach"),
             "no bar and the single page")

# V3 precondition: bravo is the selected rover in the last reading before the change.
pre = [d for d in dom if d["t"] < marks.get("p4_change", 0)][-1:]
if not pre:
    results.append(("V3 precondition", "INCONCLUSIVE", "no reading before the p4 change"))
elif pre[0].get("roverVital") == "Bravo" and "rover=bravo" in pre[0].get("search", "") and pre[0].get("selectedChip") == ["Bravo"]:
    results.append(("V3 precondition", "PASS", f"bravo selected in the last reading before the change ({pre[0]['t']})"))
else:
    results.append(("V3 precondition", "FAIL", f"last reading before the change: {json.dumps(pre)}"))

# V5: no command message in any switch window.
records = []
witness_live = {}
for phase in ["p1", "p2", "p3", "p4", "p5"]:
    rec_dir = EVID / f"stack_{phase}" / "records"
    w = load_jsonl(rec_dir / "witness.jsonl")
    witness_live[phase] = bool(w) and any(r.get("topic") == PROBE_TOPIC for r in w)
    for f in sorted(rec_dir.glob("*.jsonl")) if rec_dir.exists() else []:
        for r in load_jsonl(f) or []:
            records.append({**r, "file": f"{phase}/{f.name}"})
windows = []
problems = []
for phase in ["p2", "p3", "p4", "p5"]:
    answer = first_answer(phase)
    start = marks.get(f"{phase}_change")
    if answer is None or start is None:
        problems.append(f"{phase}: window unknown")
        continue
    w0, w1 = start - 5000, answer + 15000
    windows.append((phase, w0, w1))
    prev = {"p2": "p1", "p3": "p2", "p4": "p3", "p5": "p4"}[phase]
    if not witness_live[prev] or not witness_live[phase]:
        problems.append(f"{phase}: witness of {prev} or {phase} recorded no probe")
    if marks.get(f"{phase}_down_start", 1e18) < w1:
        problems.append(f"{phase}: the stack went down before the window ended")
hits = [r for r in records if r.get("topic") != PROBE_TOPIC
        and any(w0 <= r["t"] * 1000 <= w1 for _, w0, w1 in windows)]
all_cmds = [r for r in records if r.get("topic") != PROBE_TOPIC]
if hits:
    verdict("V5 no command during a switch", "FAIL", f"{len(hits)} records in switch windows: {json.dumps(hits)[:600]}")
elif problems:
    verdict("V5 no command during a switch", "INCONCLUSIVE", "; ".join(problems))
else:
    verdict("V5 no command during a switch", "PASS",
            f"0 records in windows {[(p, int(a), int(b)) for p, a, b in windows]}; witness probe seen in every phase; "
            f"command records over the whole run (any time): {len(all_cmds)}")

# V6: the 15 s outage keeps the rover bar.
o0, o1 = marks.get("outage_start"), first_answer("p3")
if o0 is None or o1 is None:
    verdict("V6 outage keeps the bar", "INCONCLUSIVE", "outage marks or the p3 answer missing")
else:
    during = [d for d in dom if o0 <= d["t"] < o1]
    down_polls = [p for p in poll if o0 <= p["t"] < o1 and p.get("http") != "200"]
    bad = [d for d in during if not d.get("bar") or d.get("cannotReach") or d.get("connecting")]
    bad_log = [m for m in (mode_log or []) if o0 <= m["t"] < o1 and (not m.get("bar") or m.get("cannotReach"))]
    if len(during) < 14 or len(down_polls) < 20:
        verdict("V6 outage keeps the bar", "INCONCLUSIVE",
                f"{len(during)} readings / {len(down_polls)} failed host polls in the outage ({o1 - o0} ms)")
    elif bad or bad_log:
        verdict("V6 outage keeps the bar", "FAIL", f"{json.dumps((bad + bad_log)[:3])}")
    else:
        verdict("V6 outage keeps the bar", "PASS",
                f"{len(during)} readings over {o1 - o0} ms of outage ({len(down_polls)} host polls without an answer), "
                f"bar present and no 'Cannot reach' in each; page-timed mode log has no change to it")


# V7: in multi phases every /api/* or /ws/* request but /api/rovers and /ws/fleet names a rover.
def multi_intervals():
    if not mode_log:
        return None
    out, start = [], None
    for m in mode_log:
        if m.get("bar") and start is None:
            start = m["t"]
        elif not m.get("bar") and start is not None:
            out.append((start, m["t"]))
            start = None
    if start is not None:
        out.append((start, 1e18))
    return out


intervals = multi_intervals()
EXEMPT = {"/api/rovers", "/ws/fleet"}
CONTRACT_UNSCOPED = EXEMPT | {"/api/ekf_origin/default", "/api/command"}  # rover.js UNSCOPED_PATHS
req_log = json.loads((EVID / "req_log.json").read_text()) if (EVID / "req_log.json").exists() else None


def api_ws(url):
    return re.match(r"^/(api|ws)/", urlsplit(url).path) is not None


def unnamed(url, exempt):
    u = urlsplit(url)
    return u.path not in exempt and "rover" not in parse_qs(u.query)


# CDP: one request per fetch, one webSocketCreated per socket (a refused socket
# sends no handshake, so ws-request would undercount).
cdp_count = sum(1 for e in net if e["kind"] in ("request", "ws-created") and e.get("url") and api_ws(e["url"]))
if not req_log:
    verdict("V7 multi requests name a rover", "INCONCLUSIVE", "no in-page request log (req_log.json)")
else:
    in_multi = [r for r in req_log if r["bar"] and api_ws(r["url"])]
    page_count = sum(1 for r in req_log if api_ws(r["url"]))
    bad = [r for r in in_multi if unnamed(r["url"], EXEMPT)]
    bad_contract = [r for r in in_multi if unnamed(r["url"], CONTRACT_UNSCOPED)]
    cover = f"in-page log {page_count} /api|/ws calls, CDP {cdp_count} (should match)"
    if len(in_multi) < 20 or page_count != cdp_count:
        verdict("V7 multi requests name a rover", "INCONCLUSIVE", f"{len(in_multi)} calls in multi mode; {cover}")
    elif bad:
        verdict("V7 multi requests name a rover", "FAIL",
                f"{len(bad)} of {len(in_multi)} calls made while the rover bar was shown name no rover: "
                f"{sorted({urlsplit(r['url']).path for r in bad})}, at {[r['t'] for r in bad]}; {cover}")
    else:
        verdict("V7 multi requests name a rover", "PASS",
                f"{len(in_multi)} calls made while the rover bar was shown, each names a rover; {cover}")
    results.append(("V7-info contract's unscoped list (rover.js UNSCOPED_PATHS; not a verdict)", "INFO",
                    f"{len(bad_contract)} calls in multi mode without rover= outside {sorted(CONTRACT_UNSCOPED)}"))
if intervals is not None:
    timed = []
    for e in net:
        if e["kind"] in ("request", "ws-request") and e.get("url") and api_ws(e["url"]) and unnamed(e["url"], CONTRACT_UNSCOPED):
            t = e.get("wallMs", e["t"])
            near = min(abs(t - b) for a, b in intervals)
            if any(a <= t < b for a, b in intervals):
                timed.append((t, urlsplit(e["url"]).path, f"{near} ms before the page-timed end of multi mode"))
    results.append(("V7-info time-interval method (CDP wallTime vs MutationObserver; not a verdict)", "INFO",
                    f"{len(timed)} unscoped requests inside multi intervals: {timed[:6]}"))


# V8: test suites.
def read_counts(name):
    for d in (EVID, EVID.parent):
        f = d / name
        if f.exists():
            return f.read_text()
    return None


before, after, pyt = read_counts("npm_test_before.txt"), read_counts("npm_test_after.txt"), read_counts("pytest.txt")
if not (before and after and pyt):
    verdict("V8 test suites", "INCONCLUSIVE", "npm_test_before.txt, npm_test_after.txt or pytest.txt missing")
else:
    def nums(text, key):
        m = re.search(rf"# {key} (\d+)", text)
        return int(m.group(1)) if m else None
    b_pass, a_pass, a_fail = nums(before, "pass"), nums(after, "pass"), nums(after, "fail")
    py = re.search(r"(\d+) passed", pyt)
    py_fail = re.search(r"(\d+) failed", pyt)
    ok = a_fail == 0 and a_pass is not None and b_pass is not None and a_pass >= b_pass and py and not py_fail
    verdict("V8 test suites", "PASS" if ok else "FAIL",
            f"npm test before {b_pass} pass, after {a_pass} pass / {a_fail} fail; pytest {py.group(0) if py else 'no count'}"
            f"{' / ' + py_fail.group(0) if py_fail else ''}")

lines = [f"{state:12s} {name}: {detail}" for name, state, detail in results]
(EVID / "verdicts.txt").write_text("\n".join(lines) + "\n")
print("\n".join(lines))
sys.exit(0 if all(s in ("PASS", "INFO") for _, s, _ in results) else 1)
