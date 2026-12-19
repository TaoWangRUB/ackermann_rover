#!/usr/bin/env python3
"""Verdicts of the page-driven simulator proof (tasks 8.3 and 8.6).

Reads what sim_page_proof.mjs recorded under <out>/page/ (CDP network events,
DOM readings, step times, sim's /api/status and /api/ego samples) and the proof
stack's records under <out>/stack/records/ (witness.jsonl: every command and
ACK topic on the shared broker; fake.jsonl: what the fake rover received).
What was sent is judged from the records and the network events; the page's
DOM only for what is on screen. The rules are in sim_rover_proof.sh's header.

usage: sim_page_verdicts.py <out dir>
Appends one "PASS|FAIL <rule>: ..." line per rule to <out>/result.txt and
prints it. The exit code is 0; sim_rover_proof.sh decides from result.txt.
"""
import json
import math
import sys
from pathlib import Path
from urllib.parse import urlparse

OUT = Path(sys.argv[1])
PAGE = OUT / 'page'
RECORDS = OUT / 'stack' / 'records'
result = open(OUT / 'result.txt', 'a')

NOT_FRESH = ('No data', 'No telemetry', 'Armed? No telemetry', 'No fleet link')
STOPPED_VX = 0.05      # m/s: 10 % of the 0.5 m/s command, about the standstill noise
SWITCH_ZERO_S = 1.0    # the last drive to sim comes within this after the click
STOP_WITHIN_S = 3.0
DIST_AFTER_S = 5.0
DIST_AFTER_MAX = 1.0   # m: 2 s at the commanded 0.5 m/s
ARMED_WITHIN_S = 5.0
ESTOP_TOAST_S = 7.0
BAR_WINDOW_S = 8.0     # the bar E-STOP with no rover selected: press to +8 s
PLAIN_TOAST_S = 7.0    # a toast that is not sticky goes after 7 s (App.jsx useToasts)
# Matching a broker message to the page's POST: the POST is seen by CDP at
# most this long after the broker message (event delivery order), and at most
# MATCH_BEFORE_S before it.
MATCH_AFTER_S = 0.5
MATCH_BEFORE_S = 5.0


def verdict(ok, rule, text):
    line = f"{'PASS' if ok else 'FAIL'} {rule}: {text}"
    print(line, flush=True)
    result.write(line + '\n')
    result.flush()


def load_json(path, default):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return default


def load_jsonl(path):
    try:
        return [json.loads(x) for x in path.read_text().splitlines() if x.strip()]
    except OSError:
        return []


net = load_jsonl(PAGE / 'network.jsonl')
states = load_json(PAGE / 'states.json', {})
m = load_json(PAGE / 'marks.json', {})
marks, notes, rest = m.get('marks', {}), m.get('notes', []), m.get('restCommands', [])
names = m.get('names', {'sim': 'sim', 'fake': 'fake'})
SIM, FAKE = names.get('sim', 'sim'), names.get('fake', 'fake')
samples = load_json(PAGE / 'samples.json', [])
witness = load_jsonl(RECORDS / 'witness.jsonl')
fake_rec = load_jsonl(RECORDS / 'fake.jsonl')

if not marks:
    for rule in ('bar-estop-no-selection', 'bar-estop-not-confirmed', 'page-fresh', 'page-arm', 'page-drive', 'switch', 'chip-estop', 'accounted'):
        verdict(False, rule, f'no page data in {PAGE} (sim_page_proof.mjs did not finish)')
    sys.exit(0)

sec = lambda k: marks[k] / 1000 if k in marks else None  # noqa: E731  host epoch s, the records' clock
rest_ids = {c.get('cmd_id') for c in rest if c.get('cmd_id')}
by_rest = ' (armed by REST)' if states.get('armed_via') == 'rest' else ''


def commands(records, topic=None, t0=0.0, t1=float('inf')):
    return [r for r in records if r.get('kind') == 'command' and t0 <= r['t'] < t1
            and (topic is None or r['topic'] == topic)]


def speed_steer(r):
    p = r.get('params') or {}
    return p.get('speed_ms', p.get('speed')), p.get('steering')


def is_zero(r):
    return all(v in (0, 0.0) for v in speed_steer(r))


def page_posts():
    """The page's POST /api/command requests: (t s, rover, CMD_ type)."""
    out = []
    for e in net:
        if e.get('kind') != 'request' or e.get('method') != 'POST' or urlparse(e['url']).path != '/api/command':
            continue
        try:
            body = json.loads(e.get('postData') or '{}')
        except ValueError:
            body = {}
        out.append({'t': e['t'] / 1000, 'rover': body.get('rover'),
                    'type': 'CMD_' + str(body.get('cmd_type', '')).upper()})
    return out


def sample_at(t, after=False):
    """The last sample at or before t (after=False) or the first at or after t."""
    ok = [s for s in samples if s.get('pose') is not None and s.get('vx') is not None]
    if after:
        return next((s for s in ok if s['t'] / 1000 >= t), None)
    before = [s for s in ok if s['t'] / 1000 <= t]
    return before[-1] if before else None


def dist(a, b):
    return math.dist(a['pose'], b['pose']) if a and b else None


def rnd(x, n=2):
    return None if x is None else round(x, n)


posts = page_posts()

# ── bar E-STOP with no rover selected (the fake never answers) ───────
t_bar = sec('bar_press')
bar_end = t_bar + BAR_WINDOW_S if t_bar else None
bar_w = commands(witness, None, t_bar, bar_end) if t_bar else []
bar_estops = [r for r in bar_w if r['topic'] == 'rover/fake/cmd/estop']
bar_ids = {bar_estops[0]['cmd_id']} if len(bar_estops) == 1 else set()
bar_posts = [p for p in posts if t_bar and t_bar <= p['t'] < bar_end]
bar_other = []
for e in net:
    if e.get('kind') not in ('request', 'ws-created') or not (t_bar and t_bar <= e['t'] / 1000 < bar_end):
        continue
    u = urlparse(e['url'])
    if not (u.path.startswith('/api/') or u.path.startswith('/ws/')):
        continue
    if u.path == '/api/command' and e.get('method') == 'POST':
        continue  # judged as bar_posts
    if u.path == '/api/command/history' and u.query == 'rover=fake':
        continue
    if 'rover=' in u.query:
        bar_other.append(e['url'])
be = states.get('bar_estop') or {}
verdict(t_bar is not None and [r['topic'] for r in bar_w] == ['rover/fake/cmd/estop']
        and [(p['type'], p['rover']) for p in bar_posts] == [('CMD_ESTOP', 'fake')] and not bar_other
        and 'Choose a rover' in be.get('cardTitles', []) and 'rover=' not in be.get('search', 'rover='),
        'bar-estop-no-selection', f"fake fresh before the press: {'bar_fresh' in marks}; witness commands in "
                                  f"{BAR_WINDOW_S} s: {[r['topic'] for r in bar_w]}; page POSTs /api/command "
                                  f"{[(p['type'], p['rover']) for p in bar_posts]}; other scoped requests {bar_other[:5]}; "
                                  f"cards {be.get('cardTitles')}; address {be.get('search')!r}")
bar_log = [x for x in ((states.get('bar_estop_later') or be).get('toastLog') or []) if t_bar and x['t'] / 1000 >= t_bar]
nc = [x for x in bar_log if x['text'].startswith(f'{FAKE}: E-STOP NOT confirmed: no answer from the rover')
      and x['text'].endswith('cut its power.') and x['t'] / 1000 - t_bar <= BAR_WINDOW_S]
on_screen_8 = [t['text'] for t in be.get('toasts', []) if t['text'].startswith(f'{FAKE}: E-STOP NOT confirmed')]
later = states.get('bar_estop_later') or {}
on_screen_later = [t['text'] for t in later.get('toasts', []) if t['text'].startswith(f'{FAKE}: E-STOP NOT confirmed')]
held = rnd((later['at'] - nc[0]['t']) / 1000, 1) if nc and later.get('at') else None
bar_conf = [x['text'] for x in bar_log if x['text'].startswith(f'{FAKE}: E-STOP confirmed')
            and x['t'] / 1000 - t_bar <= BAR_WINDOW_S]
verdict(len(nc) == 1 and on_screen_8 and on_screen_later and held is not None and held > PLAIN_TOAST_S
        and not bar_conf,
        'bar-estop-not-confirmed', f"NOT confirmed toast at {[rnd(x['t'] / 1000 - t_bar) for x in nc]} s after the press "
                                   f"(<= {BAR_WINDOW_S}): {[x['text'] for x in nc]}; on screen at +{BAR_WINDOW_S} s: "
                                   f"{bool(on_screen_8)}; sticky: still on screen {held} s after it appeared (> "
                                   f"{PLAIN_TOAST_S}, a plain toast's life): {bool(on_screen_later)}; confirmed toasts "
                                   f"{bar_conf}")

# ── page-fresh ───────────────────────────────────────────────────────
fr = states.get('fresh') or {}
chips = {c.get('name'): c.get('state') for c in fr.get('chips', [])}
fresh_s = rnd((marks['fresh'] - marks['load']) / 1000, 1) if 'fresh' in marks else None
verdict('fresh' in marks and fresh_s <= 120 and chips.get(SIM) not in NOT_FRESH + (None,)
        and chips.get(FAKE) not in NOT_FRESH + (None,) and 'LinkLIVE' in fr.get('vitals', []),
        'page-fresh', f"{fresh_s} s after loading ?rover=sim (limit 120 s); chips {chips}; "
                      f"link {[v for v in fr.get('vitals', []) if v.startswith('Link')]}")

# ── page-arm ─────────────────────────────────────────────────────────
t_arm = sec('arm_confirm')
arm_posts = [p for p in posts if p['type'] == 'CMD_ARM' and p['rover'] == 'sim']
arm_wit = commands(witness, 'rover/sim/cmd/arm')
armed_at = next((s for s in samples if t_arm is not None and s['t'] / 1000 >= t_arm and s.get('armed') is True), None)
armed_s = rnd(armed_at['t'] / 1000 - t_arm) if armed_at else None
# the bar E-STOP above is the one command fake may have got
fake_cmds = [r for r in fake_rec if r.get('kind') == 'command' and r.get('cmd_id') not in bar_ids]
card = (states.get('readiness_before_arm') or {}).get('readiness') or ''
verdict(states.get('armed_via') == 'page' and len(arm_posts) == 1 and len(arm_wit) == 1
        and armed_s is not None and armed_s <= ARMED_WITHIN_S and not fake_cmds,
        'page-arm', f"armed via {states.get('armed_via')}; page POSTs arm/sim {len(arm_posts)}; witness "
                    f"rover/sim/cmd/arm {len(arm_wit)}; /api/status armed {armed_s} s after the confirm click "
                    f"(limit {ARMED_WITHIN_S}); fake.jsonl commands other than the bar E-STOP {len(fake_cmds)}; "
                    f"readiness card before arming: {card[:300]!r}; notes {[n for n in notes if 'arm' in n.lower() or 'Activate' in n][:4]}")

# ── page-drive ───────────────────────────────────────────────────────
t_set, t_click = sec('speed_set'), sec('switch_click')
s0 = sample_at(t_set) if t_set else None
s1 = sample_at(t_click) if t_click else None
moved = dist(s0, s1)
vmax = max([s['vx'] for s in samples if t_set and t_click and t_set <= s['t'] / 1000 <= t_click
            and s.get('vx') is not None], default=None)
all_drives = [r for r in witness if r.get('kind') == 'command' and r.get('cmd_type') == 'CMD_DRIVE']
off_sim = sorted({r['topic'] for r in all_drives if r['topic'] != 'rover/sim/cmd/drive'})
fake_drives = [r for r in fake_rec if r.get('kind') == 'command' and r.get('cmd_type') == 'CMD_DRIVE']
verdict(moved is not None and moved >= 1.0 and vmax is not None and vmax >= 0.2 and all_drives
        and not off_sim and not fake_drives,
        f'page-drive{by_rest}', f"speed {(states.get('driving') or {}).get('speed')} m/s, steering "
                                f"{(states.get('driving') or {}).get('steering')} on the page; odometry moved {rnd(moved)} m "
                                f"(>= 1.0) from the speed set to the click, max vx {rnd(vmax)} m/s (>= 0.2); witness drives "
                                f"{len(all_drives)}, on other topics {off_sim}; fake.jsonl drives {len(fake_drives)}")

# ── switch (8.6) ─────────────────────────────────────────────────────
sim_drives = commands(witness, 'rover/sim/cmd/drive')
last = sim_drives[-1] if sim_drives else None
last_s = rnd(last['t'] - t_click, 3) if last and t_click else None
late = [rnd(r['t'] - t_click, 3) for r in sim_drives if t_click and r['t'] > t_click + SWITCH_ZERO_S]
fake_topic = commands(witness, 'rover/fake/cmd/drive')
after = states.get('after_switch') or {}
shown_off = after.get('driveChecked') is False or after.get('driveDisabled') is True
stop = next((s for s in samples if t_click and t_click <= s['t'] / 1000 <= t_click + STOP_WITHIN_S
             and s.get('vx') is not None and abs(s['vx']) <= STOPPED_VX), None)
stop_s = rnd(stop['t'] / 1000 - t_click) if stop else None
s5 = sample_at(t_click + DIST_AFTER_S, after=True) if t_click else None
d5 = dist(s1, s5)
vx_click = s1['vx'] if s1 else None
verdict(vx_click is not None and vx_click >= 0.2 and after.get('driveChecked') is not None,
        f'switch (setup){by_rest}', f"drive on and sim moving at the click: vx {rnd(vx_click)} m/s (>= 0.2); "
                                    f"page on {(states.get('before_switch') or {}).get('search')} with drive "
                                    f"{(states.get('before_switch') or {}).get('driveChecked')}")
verdict(last is not None and last_s is not None and is_zero(last) and 0 <= last_s <= SWITCH_ZERO_S and not late and not fake_topic
        and not fake_drives and after.get('search', '').endswith('rover=fake') and shown_off
        and stop_s is not None and d5 is not None and d5 <= DIST_AFTER_MAX,
        f'switch{by_rest}', f"last sim drive {speed_steer(last) if last else None} at {last_s} s after the click "
                            f"(<= {SWITCH_ZERO_S}); sim drives later than {SWITCH_ZERO_S} s: {late}; fake drives: topic "
                            f"{len(fake_topic)}, fake.jsonl {len(fake_drives)}; page {after.get('search')} drive checked "
                            f"{after.get('driveChecked')} disabled {after.get('driveDisabled')}; |vx| <= {STOPPED_VX} at "
                            f"{stop_s} s (<= {STOP_WITHIN_S}); moved {rnd(d5)} m from the click to +{DIST_AFTER_S} s "
                            f"(<= {DIST_AFTER_MAX})")

# ── chip-estop (F6 against the real rover_monitor) ───────────────────
t_press = sec('estop_press')
t_end = sec('end') or (t_press + 10.5 if t_press else None)
w = commands(witness, None, t_press, t_end + 1.0) if t_press else []
estops = [r for r in w if r['topic'] == 'rover/sim/cmd/estop']
for_fake = [r['topic'] for r in w if r['topic'].startswith('rover/fake/')]
eid = estops[0]['cmd_id'] if len(estops) == 1 else None
acks = [r['status'] for r in witness if r.get('kind') == 'ack' and r['topic'] == 'rover/sim/cmd/ack' and r.get('cmd_id') == eid]
# rover_monitor sends ACK_RECEIVED for every command before its answer; the
# answer to an E-STOP must be ACK_COMPLETED and nothing failed or rejected.
ack_ok = 'ACK_COMPLETED' in acks and not {'ACK_FAILED', 'ACK_REJECTED'} & set(acks)
log = [x for x in ((states.get('final') or {}).get('toastLog') or (states.get('after_estop') or {}).get('toastLog') or [])
       if t_press and x['t'] / 1000 >= t_press]
confirmed = [x for x in log if x['text'].startswith(f'{SIM}: E-STOP confirmed')]
in_time = [x for x in confirmed if x['t'] / 1000 - t_press <= ESTOP_TOAST_S]
not_conf = [x['text'] for x in log if x['text'].startswith(f'{SIM}: E-STOP NOT confirmed')]
disarmed = next((s for s in samples if t_press and s['t'] / 1000 >= t_press and s.get('armed') is False), None)
last_status = next((s for s in reversed(samples) if s.get('armed') is not None), None)
ae = states.get('after_estop') or {}
verdict(len(estops) == 1 and not for_fake and ack_ok and len(confirmed) == 1 and len(in_time) == 1 and not not_conf
        and disarmed is not None and last_status is not None and last_status['armed'] is False
        and ae.get('search', '').endswith('rover=fake'),
        f'chip-estop{by_rest}', f"witness from the press: {[r['topic'] for r in w]}; sim ACKs {acks}; confirmed toasts at "
                                f"{[rnd(x['t'] / 1000 - t_press) for x in confirmed]} s (one, <= {ESTOP_TOAST_S}): "
                                f"{[x['text'] for x in confirmed]}; NOT confirmed {not_conf}; /api/status not armed "
                                f"{rnd(disarmed['t'] / 1000 - t_press) if disarmed else None} s after the press, last "
                                f"armed={last_status['armed'] if last_status else None}; address {ae.get('search')}")

# ── accounted ────────────────────────────────────────────────────────
seen = [r for r in witness if r.get('kind') == 'command']
from_rest = [r for r in seen if r.get('cmd_id') in rest_ids]
unused = sorted(posts, key=lambda p: p['t'])
unmatched, other_topic = [], []
for r in sorted((r for r in seen if r.get('cmd_id') not in rest_ids), key=lambda r: r['t']):
    parts = r['topic'].split('/')
    rover = parts[1] if len(parts) == 4 and parts[0] == 'rover' and parts[2] == 'cmd' else None
    if rover not in ('sim', 'fake'):
        other_topic.append(r['topic'])
        continue
    hit = next((p for p in unused if p['rover'] == rover and p['type'] == r['cmd_type']
                and r['t'] - MATCH_BEFORE_S <= p['t'] <= r['t'] + MATCH_AFTER_S), None)
    if hit is None:
        unmatched.append((r['topic'], r['cmd_type'], r['t']))
    else:
        unused.remove(hit)
verdict(not unmatched and not other_topic,
        f'accounted{by_rest}', f"{len(seen) - len(from_rest)} witness commands, each matched to one page POST "
                               f"/api/command of the same rover and type ({len(posts)} POSTs); unmatched {unmatched[:5]}; "
                               f"on a topic of no listed rover {other_topic[:5]}; REST set-up commands "
                               f"{[(c['cmd_type'], c['rover'], c.get('cmd_id')) for c in rest]} seen "
                               f"{[r['topic'] for r in from_rest]}")
