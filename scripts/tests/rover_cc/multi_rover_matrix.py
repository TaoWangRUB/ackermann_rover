#!/usr/bin/env python3
"""Proof runner for the multi-rover Control Center on its private stack.

Runs against a stack started by scripts/multi_rover_proof_stack.sh (it reads
DIR/stack.env), through the Control Center's REST and WebSocket interface only,
and judges by what the broker saw (the witness) and what each fake rover
received (their record files). The verdict rules below are fixed before a run;
they come from the specs of openspec/changes/archive/2026-12-19-add-multi-rover-control-center
(rover-identity, control-center, command-system) and are NOT read from the
Control Center's code.

Phases (--phase, default all that fit the stack's mode):
  matrix  every command type the gate accepts (14) x target a, b, and the
          requests that name no rover, an unlisted one, two, a non-string, an
          empty or an upper-case id. Accepted: exactly one publish, on
          rover/<target>/cmd/<verb>, received by the target's fake once, by no
          other fake, an ACK back naming the target in the history. Rejected:
          nothing published at all (witness and fakes unchanged). Plus
          set_param, which the gate refuses today: refused for every target.
          Plus "B armed, A not": a drive for A is refused by A's own state.
  silent  "A is silent, B is healthy": A's fake is stopped; arm B goes through
          to B only, arm A is refused (stale), E-STOP A passes (bypass) and
          reaches rover/a/cmd/estop.
  ack     a command for A gets an ACK on rover/b/cmd/ack: ignored (the command
          stays SENT, the log names both ids); the ACK on rover/a/cmd/ack
          resolves it.
  data    each rover's page data is its own (battery and power_mode of its
          fake); /api/status, /ws/health without or with an unlisted rover are
          refused; GET /api/rovers lists the ids.
  single  (stack --single) today's behaviour: no rover key anywhere, a `rover`
          parameter or body key is refused, commands reach the one rover on
          rover/cmd/<verb>.

Usage: multi_rover_matrix.py --stack DIR [--phase NAME ...] [--out FILE.tsv]
Needs the Control Center's test venv (protobuf, websockets) with
PYTHONPATH=control_center; stdlib for the rest. Exit 0 = every row passed.
"""
import argparse
import json
import subprocess
import sys
import time
import urllib.error
import urllib.request

SETTLE_S = 1.5   # how long a cell waits for a message that should not come (3 health periods)

# (command type, topic verb, params that pass the gate, state the target must be in)
COMMANDS = [
    ("nav_goal", "goal", {"latitude": 1.0, "longitude": 2.0}, "armed"),
    ("arm", "arm", {}, "disarmed"),
    ("disarm", "disarm", {}, "disarmed"),
    ("set_mode", "mode", {"mode_name": "RoverSpeedRate"}, "disarmed"),
    ("estop", "estop", {}, "disarmed"),
    ("cancel_goal", "cancel_goal", {}, "disarmed"),
    ("drive", "drive", {"speed_ms": 0.0, "steering": 0.0}, "armed"),
    ("record", "record", {"action": "toggle"}, "disarmed"),
    ("register_mode", "register_mode", {"mode_name": "ProofMode"}, "disarmed"),
    ("unregister_mode", "unregister_mode", {"mode_name": "ProofMode"}, "disarmed"),
    ("set_ekf_origin", "ekf_origin", {"latitude_deg": 51.0, "longitude_deg": 7.0, "altitude_m": 100.0}, "disarmed"),
    ("set_network_mode", "network", {"mode": "auto"}, "disarmed"),
    ("restart", "restart", {"scope": "navigation"}, "disarmed"),
    ("set_camera_exposure", "camera_exposure", {"exposure": 80, "gain": 16}, "disarmed"),
]


def bad_targets(ids):
    """Requests that must publish nothing, whatever the rovers' state: (label, value, present)."""
    a, b = ids[0], ids[1]
    return [
        ("no rover", None, False),
        ("unlisted id", "zz", True),
        ("two ids (list)", [a, b], True),
        ("two ids (string)", f"{a},{b}", True),
        ("non-string", 5, True),
        ("empty string", "", True),
        ("upper case", a.upper(), True),
        ("padded with a space", f" {a}", True),
    ]


class Stack:
    def __init__(self, directory):
        self.env = dict(l.rstrip("\n").split("=", 1) for l in open(f"{directory}/stack.env") if "=" in l)
        self.url = self.env["CC_URL"]
        self.multi = self.env["CC_MODE"] == "multi"
        self.fakes = self.env["FAKE_ROVERS"].split()
        self.project = self.env["STACK_PROJECT"]
        self.records = self.env["RECORDS_DIR"]

    def container(self, service):
        return f"{self.project}-{service}-1"

    def get(self, path):
        try:
            with urllib.request.urlopen(self.url + path, timeout=5) as r:
                return r.status, json.loads(r.read() or b"null")
        except urllib.error.HTTPError as e:
            body = e.read()
            try:
                return e.code, json.loads(body)
            except ValueError:
                return e.code, body.decode(errors="replace")

    def post(self, path, body):
        req = urllib.request.Request(self.url + path, json.dumps(body).encode(),
                                     {"content-type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                return r.status, json.loads(r.read() or b"null")
        except urllib.error.HTTPError as e:
            body = e.read()
            try:
                return e.code, json.loads(body)
            except ValueError:
                return e.code, body.decode(errors="replace")

    def lines(self, name):
        try:
            return [json.loads(l) for l in open(f"{self.records}/{name}.jsonl")]
        except FileNotFoundError:
            return []

    def mark(self):
        """Counts of every record file, to cut a window out of them later."""
        return {n: len(self.lines(n)) for n in ["witness", *self.fakes]}

    def since(self, mark, kind="command"):
        return {n: [r for r in self.lines(n)[mark[n]:] if r["kind"] == kind] for n in mark}

    def command(self, cmd_type, params, rover="__omit__"):
        body = {"cmd_type": cmd_type, "params": params}
        if rover != "__omit__":
            body["rover"] = rover
        return self.post("/api/command", body)

    def history(self, rover):
        """The command history of one rover (the anonymous one in single mode), newest first."""
        code, records = self.get("/api/command/history" + (f"?rover={rover}" if self.multi else ""))
        return records if code == 200 and isinstance(records, list) else []

    def status(self, rover):
        return self.get("/api/status" + (f"?rover={rover}" if rover else ""))

    def armed(self, rover):
        code, d = self.status(rover)
        h = (d.get("health") or {}) if code == 200 else {}
        # The page's JSON comes from protobuf, which leaves out a false boolean.
        return bool((h.get("data") or {}).get("px4", {}).get("armed")), h.get("stale")

    def wait(self, pred, seconds=40.0):
        end = time.time() + seconds
        while time.time() < end:
            try:
                if pred():
                    return True
            except Exception:
                pass
            time.sleep(0.25)
        return False

    def ensure(self, rover, state):
        want = state == "armed"
        if self.armed(rover)[0] == want:
            return True
        self.command("arm" if want else "disarm", {}, rover if self.multi else "__omit__")
        return self.wait(lambda: self.armed(rover)[0] == want, 12.0)


class Report:
    def __init__(self):
        self.rows = []

    def add(self, phase, what, expected, observed, ok):
        self.rows.append((phase, what, expected, observed, "PASS" if ok else "FAIL"))
        print(f"{'ok  ' if ok else 'FAIL'} [{phase}] {what}: {observed}" + ("" if ok else f"   (expected: {expected})"), flush=True)

    @property
    def failed(self):
        return [r for r in self.rows if r[4] == "FAIL"]


def accepted(code, resp):
    return code == 200 and isinstance(resp, dict) and resp.get("status") == "sent" and resp.get("cmd_id")


def refused(code, resp):
    return (code >= 400) or (isinstance(resp, dict) and resp.get("status") == "rejected" and not resp.get("cmd_id"))


def total(window):
    return {n: len(v) for n, v in window.items()}


def check_accepted(st, rep, phase, what, cmd, verb, target, window, code, resp):
    """Exactly one publish for the target, nowhere else."""
    cmd_id = resp.get("cmd_id") if isinstance(resp, dict) else None
    w = window["witness"]
    ok = bool(accepted(code, resp)) and len(w) == 1 and w[0]["cmd_id"] == cmd_id
    ok = ok and w[0]["topic"] == (f"rover/{target}/cmd/{verb}" if st.multi else f"rover/cmd/{verb}")
    for fake in st.fakes:
        mine = window[fake]
        if (fake == target) or not st.multi:
            ok = ok and len(mine) == 1 and mine[0]["cmd_id"] == cmd_id and mine[0]["topic"] == f"rover/cmd/{verb}"
        else:
            ok = ok and len(mine) == 0
    rep.add(phase, f"{cmd} -> {target}", f"1 publish on rover/{target}/cmd/{verb}, received by {target} only", f"HTTP {code} {resp if not ok else 'one publish, right topic, right rover'}; counts {total(window)}", ok)
    return cmd_id


def check_nothing(st, rep, phase, what, window, code, resp):
    ok = bool(refused(code, resp)) and not any(window.values())
    rep.add(phase, what, "refused, nothing published", f"HTTP {code} {json.dumps(resp)[:120]}; messages {total(window)}", ok)


def phase_matrix(st, rep, only=None):
    ids = st.fakes
    for cmd, verb, params, need in COMMANDS:
        if only and cmd not in only:
            continue
        for target in ids:
            for other in ids:
                st.ensure(other, need)
            time.sleep(1.0)
            mark = st.mark()
            code, resp = st.command(cmd, params, target)
            time.sleep(SETTLE_S)
            window = st.since(mark)
            cmd_id = check_accepted(st, rep, "matrix", f"{cmd}", cmd, verb, target, window, code, resp)
            if cmd != "drive" and cmd_id:
                hist = [h for h in st.history(target) if h.get("cmd_id") == cmd_id]
                acks = [r for r in st.since(mark, "ack")["witness"] if r["cmd_id"] == cmd_id]
                ok = bool(hist) and hist[-1].get("rover") == target and hist[-1]["ack_status"] in ("ACK_ACCEPTED", "ACK_COMPLETED") \
                    and acks and all(a["topic"] == f"rover/{target}/cmd/ack" for a in acks)
                rep.add("matrix", f"{cmd} -> {target}: ACK", f"history names {target}, ACK on rover/{target}/cmd/ack",
                        f"history {hist[-1] if hist else None}", ok)
        for label, value, present in bad_targets(ids):
            for other in ids:
                st.ensure(other, need)
            time.sleep(1.0)
            mark = st.mark()
            code, resp = st.command(cmd, params, value if present else "__omit__")
            time.sleep(SETTLE_S)
            check_nothing(st, rep, "matrix", f"{cmd} with {label}", st.since(mark), code, resp)
        for other in ids:
            st.ensure(other, "disarmed")
    # set_param: the gate has no rule for it and refuses it, for every target.
    for target in ids:
        mark = st.mark()
        code, resp = st.command("set_param", {"param_name": "X", "param_value": "1"}, target)
        time.sleep(SETTLE_S)
        check_nothing(st, rep, "matrix", f"set_param -> {target} (refused by the gate today)", st.since(mark), code, resp)
    # B armed, A not: the drive for A is refused by A's own state, B's drive goes through.
    a, b = ids[0], ids[1]
    st.ensure(a, "disarmed"); st.ensure(b, "armed"); time.sleep(1.0)
    mark = st.mark()
    code, resp = st.command("drive", {"speed_ms": 0.0, "steering": 0.0}, a)
    time.sleep(SETTLE_S)
    check_nothing(st, rep, "matrix", f"drive -> {a} while only {b} is armed", st.since(mark), code, resp)
    mark = st.mark()
    code, resp = st.command("drive", {"speed_ms": 0.0, "steering": 0.0}, b)
    time.sleep(SETTLE_S)
    check_accepted(st, rep, "matrix", f"drive -> {b} while {a} is not armed", "drive", "drive", b, st.since(mark), code, resp)
    st.ensure(b, "disarmed")


def phase_silent(st, rep):
    a, b = st.fakes[0], st.fakes[1]
    st.ensure(a, "disarmed"); st.ensure(b, "disarmed")
    subprocess.run(["docker", "stop", st.container(f"fake-{a}")], check=True, capture_output=True)
    try:
        stale = st.wait(lambda: st.armed(a)[1] is True, 45.0)
        rep.add("silent", f"{a} becomes stale after its fake stopped", "stale within 45 s", f"stale={stale}", stale)
        rep.add("silent", f"{b} stays fresh", "fresh", f"stale={st.armed(b)[1]}", st.armed(b)[1] is False)
        mark = st.mark()
        code, resp = st.command("arm", {}, b)
        time.sleep(SETTLE_S)
        w = st.since(mark)
        rep.add("silent", f"arm -> {b} while {a} is silent", f"1 publish on rover/{b}/cmd/arm",
                f"HTTP {code}; witness {[r['topic'] for r in w['witness']]}; counts {total(w)}",
                bool(accepted(code, resp)) and [r["topic"] for r in w["witness"]] == [f"rover/{b}/cmd/arm"] and len(w[b]) == 1)
        st.ensure(b, "disarmed")
        mark = st.mark()
        code, resp = st.command("arm", {}, a)
        time.sleep(SETTLE_S)
        check_nothing(st, rep, "silent", f"arm -> {a} (stale)", st.since(mark), code, resp)
        mark = st.mark()
        code, resp = st.command("estop", {}, a)
        time.sleep(SETTLE_S)
        w = st.since(mark)
        rep.add("silent", f"estop -> {a} with stale telemetry passes the gate", f"1 publish on rover/{a}/cmd/estop, none to {b}",
                f"HTTP {code}; witness {[r['topic'] for r in w['witness']]}; {b} got {len(w[b])}",
                bool(accepted(code, resp)) and [r["topic"] for r in w["witness"]] == [f"rover/{a}/cmd/estop"] and len(w[b]) == 0)
    finally:
        subprocess.run(["docker", "start", st.container(f"fake-{a}")], check=True, capture_output=True)
        st.wait(lambda: st.armed(a)[1] is False, 45.0)


def forge_ack(st, topic, cmd_id, status):
    from proto import rover_health_pb2 as pb
    ack = pb.CommandAck()
    ack.cmd_id = cmd_id
    ack.cmd_type = pb.CMD_CANCEL_GOAL
    ack.status = status
    ack.message = "forged by the proof runner"
    subprocess.run(["docker", "exec", "-i", st.container("shared"), "mosquitto_pub", "-p", "1883",
                    "-t", topic, "-q", "1", "-s"], input=ack.SerializeToString(), check=True, capture_output=True)


def phase_ack(st, rep):
    from proto import rover_health_pb2 as pb
    a, b = st.fakes[0], st.fakes[1]
    subprocess.run(["docker", "stop", st.container(f"fake-{a}")], check=True, capture_output=True)
    try:
        st.wait(lambda: st.armed(a)[1] is True, 45.0)
        mark = st.mark()
        code, resp = st.command("cancel_goal", {}, a)     # bypasses the gate; nobody answers: it stays pending
        cmd_id = resp.get("cmd_id") if isinstance(resp, dict) else None
        rep.add("ack", f"cancel_goal -> {a} is published and pending", "accepted", f"HTTP {code} {resp}", bool(accepted(code, resp)))
        forge_ack(st, f"rover/{b}/cmd/ack", cmd_id, pb.ACK_COMPLETED)
        time.sleep(1.0)
        hist = [h for h in st.history(a) if h.get("cmd_id") == cmd_id]
        rep.add("ack", f"an ACK for {a}'s command from {b} is ignored", "history stays SENT", f"{hist[-1] if hist else None}",
                bool(hist) and hist[-1]["ack_status"] == "SENT")
        log = subprocess.run(["docker", "logs", st.container("cc")], capture_output=True, text=True)
        text = log.stdout + log.stderr
        line = next((l for l in text.splitlines() if cmd_id in l and ("ignor" in l.lower() or "other rover" in l.lower() or "mismatch" in l.lower())), "")
        rep.add("ack", "the log names the command and both rovers", f"a log line with {cmd_id}, {a} and {b}", line[-200:],
                bool(line) and a in line and b in line)
        forge_ack(st, f"rover/{a}/cmd/ack", cmd_id, pb.ACK_COMPLETED)
        time.sleep(1.0)
        hist = [h for h in st.history(a) if h.get("cmd_id") == cmd_id]
        rep.add("ack", f"the ACK from {a} resolves it", "ACK_COMPLETED", f"{hist[-1] if hist else None}",
                bool(hist) and hist[-1]["ack_status"] == "ACK_COMPLETED" and hist[-1].get("rover") == a)
    finally:
        subprocess.run(["docker", "start", st.container(f"fake-{a}")], check=True, capture_output=True)
        st.wait(lambda: st.armed(a)[1] is False, 45.0)


def ws_first_message(url, seconds=5.0):
    from websockets.sync.client import connect
    from websockets.exceptions import InvalidStatus, InvalidHandshake
    try:
        with connect(url, open_timeout=5, close_timeout=1) as ws:
            return "open", json.loads(ws.recv(timeout=seconds))
    except InvalidStatus as e:
        return f"refused {e.response.status_code}", None
    except (InvalidHandshake, OSError) as e:
        return f"refused {type(e).__name__}", None
    except TimeoutError:
        return "open, no message", None


def phase_data(st, rep):
    code, d = st.get("/api/rovers")
    ids = [r["id"] for r in (d or {}).get("rovers", [])] if code == 200 else []
    rep.add("data", "GET /api/rovers", f"multi true, ids {st.fakes} among them", f"HTTP {code} {d}",
            code == 200 and d.get("multi") is True and all(f in ids for f in st.fakes))
    ws = st.url.replace("http://", "ws://")
    for n, rover in enumerate(st.fakes):
        code, s = st.status(rover)
        h = ((s or {}).get("health") or {}).get("data") or {} if code == 200 else {}
        power, batt = (h.get("jetson") or {}).get("powerMode"), (h.get("px4") or {}).get("batteryVoltageV")
        want_batt = round(15.0 - 0.8 * n, 1)
        rep.add("data", f"/api/status?rover={rover} is {rover}'s own", f"fake:{rover}, battery {want_batt}",
                f"power_mode {power}, battery {batt}", power == f"fake:{rover}" and batt is not None and abs(batt - want_batt) < 0.05)
        how, msg = ws_first_message(f"{ws}/ws/health?rover={rover}")
        power = (((msg or {}).get("data") or msg or {}).get("jetson") or {}).get("powerMode")
        rep.add("data", f"/ws/health?rover={rover} is {rover}'s own", f"fake:{rover}", f"{how}, power_mode {power}",
                how == "open" and power == f"fake:{rover}")
    for label, path in (("without rover", ""), ("unlisted rover", "?rover=zz")):
        code, d = st.get("/api/status" + path)
        rep.add("data", f"/api/status {label}", "HTTP 400 naming the valid ids", f"HTTP {code} {str(d)[:100]}",
                code == 400 and all(f in json.dumps(d) for f in st.fakes))
        how, _ = ws_first_message(f"{ws}/ws/health{path}")
        rep.add("data", f"/ws/health {label}", "handshake refused", how, how.startswith("refused"))
    code, d = st.get("/api/ego?rover=zz")
    rep.add("data", "/api/ego with an unlisted rover", "HTTP 400", f"HTTP {code}", code == 400)


def phase_single(st, rep):
    code, d = st.get("/api/rovers")
    rep.add("single", "GET /api/rovers", '{"multi": false, "rovers": []}', f"HTTP {code} {d}",
            code == 200 and d == {"multi": False, "rovers": []})
    code, d = st.status(None)
    h = (d or {}).get("health") or {} if code == 200 else {}
    rep.add("single", "/api/status without rover answers, with no rover key", "HTTP 200, no 'rover' anywhere",
            f"HTTP {code}", code == 200 and '"rover"' not in json.dumps(d))
    for path in ("/api/status?rover=x", "/api/ego?rover=x"):
        code, d = st.get(path)
        rep.add("single", f"GET {path} is refused", "HTTP 400", f"HTTP {code}", code == 400)
    ws = st.url.replace("http://", "ws://")
    how, msg = ws_first_message(f"{ws}/ws/health")
    rep.add("single", "/ws/health without rover opens and carries data", "open, a message without 'rover'", how,
            how == "open" and '"rover"' not in json.dumps(msg))
    how, _ = ws_first_message(f"{ws}/ws/health?rover=x")
    rep.add("single", "/ws/health?rover=x is refused", "handshake refused", how, how.startswith("refused"))
    for cmd, verb, params, need in COMMANDS:
        if need == "armed":
            st.ensure(None, "armed"); time.sleep(1.0)
        mark = st.mark()
        code, resp = st.command(cmd, params)
        time.sleep(SETTLE_S)
        check_accepted(st, rep, "single", cmd, cmd, verb, st.fakes[0], st.since(mark), code, resp)
        if need == "armed":
            st.ensure(None, "disarmed")
    mark = st.mark()
    code, resp = st.command("arm", {}, "a")
    time.sleep(SETTLE_S)
    check_nothing(st, rep, "single", "arm with a 'rover' key", st.since(mark), code, resp)
    hist = st.history(None)
    rep.add("single", "history records carry no rover key", "no 'rover'", f"{len(hist)} records",
            '"rover"' not in json.dumps(hist))


def bridges_stable(st, rep):
    """The same-client-id case: every rover's bridge is up and none was ever taken over."""
    for rover in st.fakes:
        out = subprocess.run(["docker", "exec", st.container(f"broker-{rover}"), "mosquitto_sub", "-p", "1883",
                              "-t", "$SYS/broker/connection/+/state", "-C", "1", "-W", "3"],
                             capture_output=True, text=True).stdout.strip()
        rep.add("bridges", f"bridge of {rover} is connected at the end", "state 1", f"state {out or 'unknown'}", out == "1")
    log = subprocess.run(["docker", "logs", st.container("shared")], capture_output=True, text=True)
    taken = [l for l in (log.stdout + log.stderr).splitlines() if "already connected" in l]
    rep.add("bridges", "no client of the shared broker was taken over", "0 'already connected' lines", f"{len(taken)}", not taken)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--stack", required=True, help="directory of the stack (has stack.env)")
    ap.add_argument("--phase", action="append", choices=["matrix", "silent", "ack", "data", "single"])
    ap.add_argument("--commands", help="matrix phase: only these command types (comma list), e.g. to repeat one row; "
                                       "a partial run is not the proof")
    ap.add_argument("--out", help="write the rows as TSV to this file")
    args = ap.parse_args()
    st = Stack(args.stack)
    phases = args.phase or (["data", "matrix", "silent", "ack"] if st.multi else ["single"])
    if st.multi and len(st.fakes) < 2:
        sys.exit("a multi-rover run needs two fake rovers (--rovers a,b)")
    rep = Report()
    for name in phases:
        print(f"== phase {name}", flush=True)
        if name == "matrix":
            phase_matrix(st, rep, set(args.commands.split(",")) if args.commands else None)
            continue
        {"silent": phase_silent, "ack": phase_ack,
         "data": phase_data, "single": phase_single}[name](st, rep)
    if st.multi:
        bridges_stable(st, rep)
    if args.out:
        with open(args.out, "w") as f:
            f.write("phase\tcheck\texpected\tobserved\tverdict\n")
            for row in rep.rows:
                f.write("\t".join(str(c).replace("\t", " ").replace("\n", " ") for c in row) + "\n")
    print(f"\n{len(rep.rows) - len(rep.failed)} PASS, {len(rep.failed)} FAIL of {len(rep.rows)} rows")
    return 1 if rep.failed else 0


if __name__ == "__main__":
    sys.exit(main())
