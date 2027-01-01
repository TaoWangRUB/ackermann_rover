#!/usr/bin/env bash
# What Nav2's lifecycle manager says about its bringup, read from a simulator session's
# sim.log. Sourced by start_sim_session.sh (stage 6), sim_doctor.sh (nav2_bringup) and
# run_scenario.sh (--all); it runs nothing.
#
# The log and not the manager's is_active service: the service is not answered while the
# bringup runs (it shares the manager's one thread) and afterwards says false for an aborted
# bringup as for one that never ran, without the reason (nav2_lifecycle_manager 1.3.11,
# lifecycle_manager.cpp). A single node's state does not tell either: a node can be active
# and the manager still give up at it a moment later, and those after it in the manager's list
# never come up.

# The manager's log lines in the file $1 without the launch's prefix, colour codes and the
# terminal's carriage return: "[INFO] text" or "[ERROR] text", in order.
nav2_manager_lines() {
    { grep -aF '[lifecycle_manager_navigation]: ' "$1" 2>/dev/null || true; } \
        | sed -nE 's/\x1b\[[0-9;]*m//g; s/\r+$//; s/^.*\[([A-Z]+)\] \[[0-9.]+\] \[lifecycle_manager_navigation\]: /[\1] /p'
}
# The manager's last word in the file $1: "active" (all its nodes are up), "aborted" (it gave
# the bringup up; it does not try again), "down" (it lost a node after the bringup and has not
# brought Nav2 up again; it tries by itself) or nothing (no such line yet, or no file).
nav2_manager_word() {
    nav2_manager_lines "$1" | awk '
        /Managed nodes are active/ { word = "active" }
        /Aborting bringup/         { word = "aborted" }
        /CRITICAL FAILURE: SERVER/ { word = "down" }
        END { if (word != "") print word }'
}
# The manager's error lines since its last bringup began (file $1), joined with " / ": the
# reason of an abort, then the abort itself.
nav2_manager_errors() {
    nav2_manager_lines "$1" | awk '
        /Starting managed nodes bringup/ { text = "" }
        sub(/^\[ERROR\] /, "")           { text = text (text == "" ? "" : " / ") $0 }
        END { if (text != "") print text }'
}
# Every loss of a node after a bringup (file $1), one line each: local time, the manager's line.
nav2_manager_losses() {
    { grep -aF '[lifecycle_manager_navigation]: CRITICAL FAILURE: SERVER' "$1" 2>/dev/null || true; } \
        | sed -nE 's/\x1b\[[0-9;]*m//g; s/\r+$//; s/^.*\[ERROR\] \[([0-9.]+)\] \[lifecycle_manager_navigation\]: /\1 /p' \
        | awk '{ $1 = strftime("%H:%M:%S", $1); print }'
}
