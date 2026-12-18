#!/usr/bin/env python3
"""Verdicts S1 and M1-M6 of the multi-rover page proof (tasks 8.5 page part, 8.6).

Reads what page_proof.mjs recorded (CDP network events, DOM readings, step
times) and the proof stack's records (witness.jsonl: every command topic on the
shared broker; <id>.jsonl: what each fake rover received). The page's own
state is used only for what is on screen; what was sent is judged from the
records and the network events.

usage: page_proof_verdicts.py <evidence dir>   (with single/, multi/,
       stack_single/records/, stack_multi/records/ in it)
Prints one PASS/FAIL line per check with the observed values; exit 1 on a FAIL.
"""
import json
import sys
from pathlib import Path
from urllib.parse import parse_qs, urlparse

EVID = Path(sys.argv[1])
fails = 0
lines = []

UNSCOPED = {'/api/rovers', '/ws/fleet', '/api/ekf_origin/default', '/api/command'}
LISTED = {'alfa', 'bravo', 'sim'}
# Cards that send commands (spec: arm, disarm, E-STOP, drive, goals, mode,
# restart, network, exposure, EKF origin, recording); Network only when the
# rover reports its network.
COMMAND_CARDS = ['Drive readiness', 'Ego view', 'Cameras', 'Network', 'Drive modes', 'Manual drive',
                 'EKF origin', 'Recording', 'Restart']


def verdict(name, ok, observed):
    global fails
    fails += 0 if ok else 1
    line = f"{'PASS' if ok else 'FAIL'}  {name}  [{observed}]"
    lines.append(line)
    print(line)


def load_jsonl(path):
    return [json.loads(x) for x in path.read_text().splitlines() if x.strip()] if path.exists() else []


def run(name):
    d = EVID / name
    marks = json.loads((d / 'marks.json').read_text())
    return (load_jsonl(d / 'network.jsonl'), json.loads((d / 'states.json').read_text()),
            marks['marks'], marks.get('notes', []))


def path_of(url):
    return urlparse(url).path


def rover_of(url):
    return parse_qs(urlparse(url).query).get('rover', [None])[0]


def server_calls(net, t0=0, t1=float('inf')):
    """Requests and sockets to the Control Center's /api and /ws."""
    out = []
    for e in net:
        if not (t0 <= e['t'] < t1) or e['kind'] not in ('request', 'ws-created'):
            continue
        p = path_of(e['url'])
        if p.startswith('/api/') or p.startswith('/ws/'):
            out.append(e)
    return out


def commands(records, prefix=None, t0=0.0, t1=float('inf')):
    return [r for r in records if r.get('kind') == 'command' and t0 <= r['t'] < t1
            and (prefix is None or r['topic'].startswith(prefix))]


def speed_steer(r):
    p = r.get('params') or {}
    return p.get('speed_ms', p.get('speed')), p.get('steering')


# ── S1: single-rover page ────────────────────────────────────────────
net, st, marks, notes = run('single')
s = st['single']
calls = server_calls(net)
with_rover = [e['url'] for e in calls if 'rover=' in e['url']]
bodies_with_rover = [e['postData'] for e in calls if e.get('postData') and '"rover"' in e['postData']]
verdict('S1 single: no rover bar', s['roverbar'] is False, f"roverbar={s['roverbar']}")
verdict('S1 single: the fake\'s 15.0 V is shown', '15.0' in s['text'],
        f"vitals={[v for v in s['vitals'] if 'V' in v]}")
verdict('S1 single: no request or socket carries rover=', not with_rover and not bodies_with_rover,
        f"{len(calls)} calls to /api and /ws; with rover: {with_rover + bodies_with_rover}")

# ── multi-rover run ──────────────────────────────────────────────────
net, st, marks, notes = run('multi')
records = EVID / 'stack_multi' / 'records'
witness = load_jsonl(records / 'witness.jsonl')
bravo_rec = load_jsonl(records / 'bravo.jsonl')
ms = lambda k: marks[k]          # host epoch ms
sec = lambda k: marks[k] / 1000  # host epoch s (the records' clock)

# M1
m1 = st['m1']
before = server_calls(net, ms('m1'), ms('m2_alfa'))
paths = sorted({path_of(e['url']) for e in before})
verdict('M1 bar with chips Alfa, Bravo, Sim', [c['name'] for c in m1['chips']] == ['Alfa', 'Bravo', 'Sim'],
        f"chips={[(c['name'], c['state']) for c in m1['chips']]}")
verdict("M1 'choose a rover' text", 'choose a rover' in m1['text'].lower(),
        f"cards={m1['cardTitles']}")
verdict('M1 before a selection only /api/rovers and /ws/fleet', set(paths) <= {'/api/rovers', '/ws/fleet'} and paths,
        f"paths={paths}")


# M2
def m2(key, rid, name, shown, hidden, t0, t1):
    s = st[key]
    titles = s['cardTitles']
    cmd_cards = [t for t in titles if t.split(' · ')[0] in COMMAND_CARDS]
    missing = [t for t in cmd_cards if not t.endswith(f' · {name}')]
    absent = [c for c in COMMAND_CARDS if c != 'Network' and not any(t.split(' · ')[0] == c for t in titles)]
    top = s['topButtons']
    verdict(f'M2 {rid}: every command card header names {name}',
            not missing and not absent and f'Disarm {name}' in top and f'E-STOP {name}' in top,
            f"command cards={cmd_cards}; without name={missing}; missing cards={absent}; top={top}")
    verdict(f'M2 {rid}: {shown} shown, {hidden} not', shown in s['text'] and hidden not in s['text'],
            f"battery vitals={[v for v in s['vitals'] if 'V' in v]}; '{hidden}' in page={hidden in s['text']}")
    scoped = [e for e in server_calls(net, t0, t1) if path_of(e['url']) not in UNSCOPED]
    wrong = [e['url'] for e in scoped if rover_of(e['url']) != rid]
    verdict(f'M2 {rid}: every rover-scoped request carries rover={rid}', scoped and not wrong,
            f"{len(scoped)} scoped; other: {wrong}")


m2('m2_alfa', 'alfa', 'Alfa', '15.0', '14.2', ms('m2_alfa'), ms('m2_bravo'))
m2('m2_bravo', 'bravo', 'Bravo', '14.2', '15.0', ms('m2_bravo'), ms('m3'))

# M3
m3 = st['m3']
verdict("M3 sim: 'No data from Sim yet' card", 'No data from Sim yet' in m3['cardTitles'], f"cards={m3['cardTitles'][:3]}")
verdict('M3 sim: neither 15.0 nor 14.2 on the page', '15.0' not in m3['text'] and '14.2' not in m3['text'],
        f"vitals={m3['vitals']}")

# M4
click = sec('m4_click')
alfa_drive = commands(witness, 'rover/alfa/cmd/drive')
before_click = [r for r in alfa_drive if r['t'] < click]
nonzero = [r for r in before_click if any(v not in (0, 0.0, None) for v in speed_steer(r))]
verdict('M4 drive to alfa before the click: >= 5, non-zero among them', len(before_click) >= 5 and nonzero,
        f"{len(before_click)} drives, {len(nonzero)} non-zero, e.g. {speed_steer(nonzero[0]) if nonzero else None}")
last = alfa_drive[-1] if alfa_drive else None
verdict('M4 last drive to alfa in the run is 0/0 within 1.0 s after the click',
        last is not None and speed_steer(last) in ((0, 0), (0.0, 0.0)) and 0 <= last['t'] - click <= 1.0,
        f"last={speed_steer(last) if last else None} at {round(last['t'] - click, 3) if last else None} s after the click")
late = [round(r['t'] - click, 3) for r in alfa_drive if r['t'] > click + 1.0]
verdict('M4 no drive to alfa later than 1.0 s after the click', not late, f"late drives at {late}")
bravo_drive = commands(witness, 'rover/bravo/cmd/drive')
bravo_got = [r for r in bravo_rec if r.get('kind') == 'command' and r.get('cmd_type') == 'CMD_DRIVE']
verdict('M4 no drive ever on rover/bravo/cmd/drive, none in bravo.jsonl', not bravo_drive and not bravo_got,
        f"witness {len(bravo_drive)}, bravo.jsonl {len(bravo_got)}")
a = st['m4_after_switch']
verdict('M4 drive shown disabled for bravo after the switch',
        a['search'].endswith('rover=bravo') and a['driveChecked'] is False,
        f"search={a['search']} driveChecked={a['driveChecked']} driveDisabled={a['driveDisabled']}")
armed = st['m4_armed']
verdict('M4 (setup) alfa armed before driving (path in notes)', any(v == 'StateARMED' for v in armed['vitals']),
        f"vitals={[v for v in armed['vitals'] if v.startswith('State')]}; notes={notes}")
disarmed = st['m4_disarmed']
verdict('M4 (cleanup) alfa disarmed again', any(v == 'StateDISARMED' for v in disarmed['vitals']),
        f"vitals={[v for v in disarmed['vitals'] if v.startswith('State')]}")

# M5
w = commands(witness, None, sec('m5'), sec('m5_end') + 1.0)
estops_b = [r for r in w if r['topic'] == 'rover/bravo/cmd/estop']
for_alfa = [r['topic'] for r in w if r['topic'].startswith('rover/alfa/')]
m5 = st['m5']
toasts = [t['text'] for t in m5['toasts']]
verdict('M5 exactly one rover/bravo/cmd/estop, nothing for alfa', len(estops_b) == 1 and not for_alfa,
        f"commands in window={[r['topic'] for r in w]}")
verdict('M5 the address still says rover=alfa', m5['search'].endswith('rover=alfa'), f"search={m5['search']}")
verdict("M5 'E-STOP confirmed' toast for Bravo", any(t.startswith('Bravo: E-STOP confirmed') for t in toasts),
        f"toasts={toasts}")

# M6
calls = server_calls(net)
selected = None
bad = []
nav = {'m1': None, 'm2_alfa': 'alfa', 'm2_bravo': 'bravo', 'm3': 'sim', 'm4_load': 'alfa',
       'm4_click': 'bravo', 'm4_after': 'alfa', 'end': None}
order = sorted((marks[k], v) for k, v in nav.items() if k in marks)


def selected_at(t):
    cur = None
    for t0, v in order:
        if t >= t0:
            cur = v
    return cur


chip_estop = (ms('m5'), ms('m5_end') + 1000)
for e in calls:
    p = path_of(e['url'])
    if p in ('/api/rovers', '/ws/fleet', '/api/ekf_origin/default'):
        continue
    if p == '/api/command':
        try:
            body = json.loads(e.get('postData') or '{}')
        except ValueError:
            body = {}
        if not (isinstance(body.get('rover'), str) and body['rover'] in LISTED):
            bad.append(('command without a listed rover', e.get('postData')))
        continue
    rid = rover_of(e['url'])
    sel = selected_at(e['t'])
    # A chip E-STOP for bravo while alfa is shown reads bravo's history (by design).
    if p == '/api/command/history' and rid == 'bravo' and chip_estop[0] <= e['t'] <= chip_estop[1]:
        continue
    if rid is None or rid != sel:
        bad.append((e['url'], f'selected {sel}'))
verdict('M6 every request and socket is unscoped, a command naming a listed rover, or carries the selected rover',
        not bad, f"{len(calls)} calls; not matching: {bad[:10]}")

(EVID / 'verdicts.txt').write_text('\n'.join(lines) + f'\nFAILS {fails}\n')
print(f'FAILS {fails}')
sys.exit(1 if fails else 0)
