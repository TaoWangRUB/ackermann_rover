#!/usr/bin/env bash
# Raise the CPU weight of Docker's cgroup (/docker: every container, the whole rover stack) so
# that a burst of CPU work in a host process cannot starve the stack. ExecStartPost of
# rover-container.service, as root.
#
# How the kernel shares the CPU (cgroup v1, kernel/sched/fair.c calc_group_shares): first among
# the top-level groups by their cpu.shares, /docker (the whole stack), system.slice and user.slice
# at 1024 each, and every task of the root group. A group's shares are split over the cores in
# proportion to its load there, so /docker weighs about 1024/6 on each of the Xavier's six cores
# when the stack keeps all of them busy, while a host service that wakes up on one core brings
# its whole 1024 there.
# Measured on the Xavier 2026-12-18 (log/d435i_stall/cgroup/cgroup_analysis.json, 20 s windows):
# two busy loops on the host: D435i colour 25.2 new frames/s, longest gap 0.85 s, raw depth 19/s.
# The same loops inside the container: 27.5/s, 0.20 s, 29.7/s. Host loops with /docker at 24576:
# 28.7/s, 0.13 s, 29.7/s (no load: 28.8/s); back at 1024: 21.8/s, 1.09 s. With 24576 the root
# supervisor still wrote its state every 3.0 s and a 1 Hz host sampler was never more than
# 16 ms late (cg_marks.csv, cg_cores.csv). Dropping the supervisor's once-a-second systemctl call
# (d942dab) had cut the all-stream pauses from 43 to 3 in 180 s (log/d435i_stall/fix/).
# 24576 = 4096 per core when the stack loads all six cores about evenly, four times a host
# group's 1024 on a core both want: a host service then still gets about a fifth of that core
# (the supervisor's tick, sshd and tailscaled need far less) and all of an idle one.
#
# Never fails the unit: on cgroup v2 or without a /docker group it says so and changes nothing.
# ROVER_CGROUP_ROOT: a fake /sys/fs/cgroup, for tests/test_container_cpu_weight.py only.
set -u
SHARES=24576
root=${ROVER_CGROUP_ROOT:-/sys/fs/cgroup}
log() { echo "[container_cpu_weight] $*"; }

if [[ -e ${root}/cgroup.controllers ]]; then
    log "cgroup v2: not handled, Docker's CPU weight left as it is"
    exit 0
fi
file=
for d in cpu,cpuacct cpu; do
    if [[ -f ${root}/${d}/docker/cpu.shares ]]; then file=${root}/${d}/docker/cpu.shares; break; fi
done
if [[ -z ${file} ]]; then
    log "no /docker group under ${root}: Docker's CPU weight left as it is"
    exit 0
fi
old=$(cat "${file}" 2>/dev/null)
if [[ ${old} == "${SHARES}" ]]; then
    log "${file}: already ${SHARES}"
elif echo "${SHARES}" 2>/dev/null > "${file}" && [[ $(cat "${file}" 2>/dev/null) == "${SHARES}" ]]; then
    log "${file}: ${old} -> ${SHARES}"
else
    log "WARNING: could not set ${file} to ${SHARES} (it reads $(cat "${file}" 2>/dev/null))"
fi
exit 0
