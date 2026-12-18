#!/usr/bin/env python3
"""Measure the traffic of /ws/fleet against the health streams (task 8.4).

Settles the hypothesis of design D7: the fleet summary rides on the existing
health event and needs no new rate. On a private stack with two fake rovers
(scripts/multi_rover_proof_stack.sh up), it opens /ws/fleet and one
/ws/health?rover=<id> per fake rover and counts messages and bytes in two
windows:

  steady    nothing changes (the fakes only publish health, 2 Hz each)
  changing  the second rover is armed and disarmed three times, 4 s apart

Verdict rules, fixed before the run (they follow the hypothesis, not a tuned
number): in each window the fleet socket's message rate does not exceed the
rate of the rovers' health streams together (the summary adds no rate of its
own), and after an arm the fleet socket shows that rover as armed within
2 s. The measured rates and bytes are the result either way.

Usage: ws_traffic.py --stack DIR [--seconds 30] [--out FILE.tsv]
Needs the Control Center's test venv (websockets); PYTHONPATH not needed.
"""
import argparse
import json
import threading
import time
import urllib.request

from websockets.sync.client import connect


def read_env(directory):
    return dict(l.rstrip("\n").split("=", 1) for l in open(f"{directory}/stack.env") if "=" in l)


class Counter(threading.Thread):
    """Reads one socket and keeps (time, bytes, parsed message) of everything it gets."""

    def __init__(self, name, url):
        super().__init__(daemon=True)
        self.name, self.url = name, url
        self.log = []
        self.stop = threading.Event()
        self.ready = threading.Event()

    def run(self):
        with connect(self.url, open_timeout=5, max_size=None) as ws:
            self.ready.set()
            while not self.stop.is_set():
                try:
                    raw = ws.recv(timeout=0.5)
                except TimeoutError:
                    continue
                try:
                    msg = json.loads(raw)
                except ValueError:
                    msg = None
                self.log.append((time.time(), len(raw), msg))

    def window(self, t0, t1):
        rows = [r for r in self.log if t0 <= r[0] < t1]
        return len(rows), sum(r[1] for r in rows)


def post_command(url, cmd_type, rover):
    req = urllib.request.Request(url + "/api/command", json.dumps({"cmd_type": cmd_type, "params": {}, "rover": rover}).encode(),
                                 {"content-type": "application/json"})
    with urllib.request.urlopen(req, timeout=5) as r:
        return json.loads(r.read())


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--stack", required=True)
    ap.add_argument("--seconds", type=float, default=30.0, help="length of each window")
    ap.add_argument("--out")
    args = ap.parse_args()
    env = read_env(args.stack)
    assert env["CC_MODE"] == "multi", "needs a multi-rover stack"
    rovers = env["FAKE_ROVERS"].split()
    assert len(rovers) >= 2, "needs two fake rovers"
    url, ws = env["CC_URL"], env["CC_URL"].replace("http://", "ws://")
    sockets = {"fleet": Counter("fleet", f"{ws}/ws/fleet")}
    for r in rovers[:2]:
        sockets[f"health:{r}"] = Counter(f"health:{r}", f"{ws}/ws/health?rover={r}")
    for s in sockets.values():
        s.start()
    for s in sockets.values():
        assert s.ready.wait(10), f"{s.url} did not open"
    time.sleep(2.0)  # the connect snapshots are not part of the windows

    second = rovers[1]
    t_steady0 = time.time()
    time.sleep(args.seconds)
    t_steady1 = t_change0 = time.time()
    latencies = []
    end = t_change0 + args.seconds
    for _ in range(3):
        for cmd in ("arm", "disarm"):
            sent = time.time()
            post_command(url, cmd, second)
            want = cmd == "arm"
            seen = None
            deadline = sent + 4.0
            while time.time() < deadline and seen is None:
                for t, _, msg in sockets["fleet"].log:
                    if t >= sent and msg and any(r.get("id") == second and bool(r.get("armed")) is want for r in msg.get("rovers", [])):
                        seen = t - sent
                        break
                time.sleep(0.05)
            latencies.append((cmd, seen))
            time.sleep(max(0.0, 4.0 - (time.time() - sent)))
    time.sleep(max(0.0, end - time.time()))
    t_change1 = time.time()
    for s in sockets.values():
        s.stop.set()

    rows, ok = [], True
    for label, t0, t1 in (("steady", t_steady0, t_steady1), ("changing", t_change0, t_change1)):
        dur = t1 - t0
        stats = {n: s.window(t0, t1) for n, s in sockets.items()}
        for n, (m, b) in stats.items():
            rows.append((label, n, m, b, round(m / dur, 2), round(b / dur, 1)))
        health_rate = sum(stats[n][0] for n in stats if n.startswith("health:")) / dur
        fleet_rate = stats["fleet"][0] / dur
        good = fleet_rate <= health_rate
        ok = ok and good
        print(f"[{label}] fleet {fleet_rate:.2f} msg/s vs health streams together {health_rate:.2f} msg/s: "
              f"{'PASS' if good else 'FAIL'}")
    late = [(c, l) for c, l in latencies if l is None or l > 2.0]
    ok = ok and not late
    print(f"[latency] fleet shows the change after: {[(c, None if l is None else round(l, 2)) for c, l in latencies]} "
          f"{'PASS' if not late else 'FAIL ' + str(late)}")
    header = "window\tsocket\tmessages\tbytes\tmsg_per_s\tbytes_per_s"
    print(header)
    for r in rows:
        print("\t".join(str(c) for c in r))
    if args.out:
        with open(args.out, "w") as f:
            f.write(header + "\n" + "\n".join("\t".join(str(c) for c in r) for r in rows) + "\n")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
