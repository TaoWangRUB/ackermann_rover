#!/usr/bin/env python3
"""Wait until Nav2's bt_navigator lifecycle node is active, then exit 0.

Runs in the container, started once by `wait_for.sh nav2` (the ExecStartPost of
rover-nav2.service):

    wait_nav2.py --until-uptime S [--total 240] [--node /bt_navigator]
    wait_nav2.py --timeout 240 [--node /bt_navigator]

One rclpy node asks the lifecycle service <node>/get_state about once a second
until the state is `active` (exit 0) or the time is up (exit 1). Before, every
poll was a new `ros2 lifecycle get` process; on the Xavier each one needed up
to ~20 s (Python start and DDS discovery under load), so the gate saw "active"
23 to 33 s late and often reported "last state: unknown".

A service that is not there yet (Nav2 still launching) or a call that is not
answered within --call-timeout seconds is no answer, not a failure: it keeps
asking until the time is up.

  --timeout S       give up after S seconds from now
  --until-uptime S  give up when /proc/uptime reaches S (wait_for.sh's deadline)
  --total S         the gate's whole limit, for the TIMEOUT line (default: S)

The lines carry the prefix `[wait_for nav2]`, like the rest of wait_for.sh's
lines, which status.sh shows. Exit codes: 0 active, 1 timeout, 130 stopped.
The pure parts (no rclpy) are tested on the host:
    python3 -m unittest discover -s scripts/rover_units/tests
"""
import argparse
import os
import sys
import time

PREFIX = '[wait_for nav2]'
ACTIVE = 'active'

# What get_state() returns: (STATE, label) or (NO_SERVICE, None) or (NO_ANSWER, None)
STATE, NO_SERVICE, NO_ANSWER = 'state', 'no service', 'no answer'


def is_active(label):
    """True when a lifecycle state label means the node is active."""
    return (label or '').strip().lower() == ACTIVE


def node_text(node):
    """'/bt_navigator' -> 'bt_navigator' (as in the journal lines before)."""
    return node.lstrip('/') or node


def active_line():
    return f'{PREFIX} Nav2 active'


def state_line(node, label):
    return f'{PREFIX} {node_text(node)}: {label}'


def last_state_text(node, last_label, service_seen):
    if last_label:
        return last_label
    service = f"{node.rstrip('/')}/get_state"
    if service_seen:
        return f'unknown (no answer from {service})'
    return f'unknown ({service} not found)'


def timeout_line(node, total_s, last_label, service_seen):
    return (f'{PREFIX} TIMEOUT: {node_text(node)} not active after {total_s:.0f}s '
            f'(last state: {last_state_text(node, last_label, service_seen)})')


def wait_active(get_state, timeout_s, node='/bt_navigator', total_s=None, period=1.0,
                call_timeout=5.0, now=time.monotonic, sleep=time.sleep, log=print):
    """Ask get_state(wait_s) about once per `period` until it reports active or
    `timeout_s` has passed. get_state returns (STATE, label), (NO_SERVICE, None)
    or (NO_ANSWER, None) and must return within wait_s. Logs each new state.
    Returns (exit code, last label or None)."""
    total_s = timeout_s if total_s is None else total_s
    deadline = now() + timeout_s
    last_label, service_seen = None, False
    while True:
        left = deadline - now()
        if left <= 0:
            break
        started = now()
        kind, label = get_state(min(call_timeout, left))
        if kind != NO_SERVICE:
            service_seen = True
        if kind == STATE:
            if label != last_label:
                log(state_line(node, label))
            last_label = label
            if is_active(label):
                log(active_line())
                return 0, label
        # Next question one period after this one began; at once after a slow
        # call, never past the deadline.
        pause = min(started + period - now(), deadline - now())
        if pause > 0:
            sleep(pause)
    log(timeout_line(node, total_s, last_label, service_seen))
    return 1, last_label


def uptime_s():
    """Seconds since boot, the clock wait_for.sh's deadline uses (the
    container shares the host's kernel, so it reads the same /proc/uptime)."""
    with open('/proc/uptime') as f:
        return float(f.read().split()[0])


def seconds_left(until_uptime, now_uptime):
    return max(0.0, until_uptime - now_uptime)


def make_get_state(node, service_name):
    """get_state(wait_s) on a persistent rclpy client (rclpy imported here, so
    the pure parts above load on the host without ROS)."""
    import rclpy
    from lifecycle_msgs.srv import GetState

    client = node.create_client(GetState, service_name)

    def get_state(wait_s):
        start = time.monotonic()
        if not client.service_is_ready():
            # Discovery: wait up to wait_s for the service to appear.
            if not client.wait_for_service(timeout_sec=wait_s):
                return NO_SERVICE, None
        left = max(0.0, wait_s - (time.monotonic() - start))
        future = client.call_async(GetState.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=left)
        if not future.done():
            client.remove_pending_request(future)
            return NO_ANSWER, None
        result = future.result()
        if result is None:
            return NO_ANSWER, None
        return STATE, result.current_state.label

    return get_state


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    when = parser.add_mutually_exclusive_group(required=True)
    when.add_argument('--timeout', type=float)
    when.add_argument('--until-uptime', type=float, metavar='S',
                      help="give up at this /proc/uptime second (wait_for.sh's own deadline, "
                           "so the Python and DDS start-up counts against it)")
    parser.add_argument('--total', type=float, default=None)
    parser.add_argument('--node', default='/bt_navigator')
    parser.add_argument('--period', type=float, default=1.0)
    parser.add_argument('--call-timeout', type=float, default=5.0)
    args = parser.parse_args(argv)

    import rclpy
    from rclpy.executors import ExternalShutdownException

    rclpy.init()
    node = rclpy.create_node(f'wait_nav2_{os.getpid()}')
    code = 1
    try:
        get_state = make_get_state(node, f"{args.node.rstrip('/')}/get_state")
        timeout = args.timeout
        if args.until_uptime is not None:
            timeout = seconds_left(args.until_uptime, uptime_s())
        code, _ = wait_active(get_state, timeout, node=args.node, total_s=args.total,
                              period=args.period, call_timeout=args.call_timeout,
                              log=lambda text: print(text, flush=True))
    except (KeyboardInterrupt, ExternalShutdownException):
        print(f'{PREFIX} stopped while waiting', flush=True)
        code = 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
