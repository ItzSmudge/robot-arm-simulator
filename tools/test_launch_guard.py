#!/usr/bin/env python3
"""Regression test for the launch-level orphan guard in sim.launch.py.

  1. with an orphan sim_node running, the launch must abort with a clear
     message and start nothing else (no viewer/recorder wired to a stale sim)
  2. with the orphan cleared, the launch must come up normally

Run inside the container:  python3 tools/test_launch_guard.py

NOTE: this must stay a *file*, not a `python -c` one-liner — a process whose
own cmdline contains the "extend_sim/sim_node" pattern matches its own `ps`
scan (and `pkill -f`) and kills itself.
"""
import os
import signal
import subprocess
import sys
import time

PATTERN = 'extend_sim/sim' + '_node'   # split so this file's cmdline can't match
LAUNCH  = ['ros2', 'launch', 'extend_bringup', 'sim.launch.py', 'use_viewer:=false']


def sim_pids():
    out = subprocess.run(['ps', '-eo', 'pid,cmd'], capture_output=True, text=True).stdout
    pids = []
    for line in out.splitlines():
        if PATTERN in line and 'test_launch_guard' not in line:
            pid = int(line.split()[0])
            if pid != os.getpid():
                pids.append(pid)
    return pids


def kill_sims():
    for pid in sim_pids():
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    time.sleep(2)


def main():
    results = []
    kill_sims()

    print('[1] launch with an orphan sim_node running')
    orphan = subprocess.Popen(['ros2', 'run', 'extend_sim', 'sim_node'],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(8)
    if not sim_pids():
        print('  FAIL: could not start the orphan')
        return 1
    r = subprocess.run(LAUNCH, capture_output=True, text=True, timeout=90)
    msg = r.stderr + r.stdout
    ok = (r.returncode != 0
          and 'already running on this ROS graph' in msg
          and 'extend_recorder_node' not in msg)   # nothing else came up
    print(f'  rc={r.returncode}, guard message present={"already running" in msg}, '
          f'no other nodes started={"extend_recorder_node" not in msg} -> '
          f'{"OK" if ok else "FAIL"}')
    results.append(ok)

    orphan.kill()
    kill_sims()

    print('\n[2] launch with the orphan cleared')
    p = subprocess.Popen(LAUNCH, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(18)
    nodes = subprocess.run(['ros2', 'node', 'list'],
                           capture_output=True, text=True, timeout=25).stdout
    topics = subprocess.run(['ros2', 'topic', 'list'],
                            capture_output=True, text=True, timeout=25).stdout
    p.send_signal(signal.SIGINT)
    time.sleep(5)
    p.kill()
    kill_sims()

    want_nodes  = ['extend_sim_node', 'extend_recorder_node']
    want_topics = ['/joint_states', '/rgb_image', '/overhead_image',
                   '/front_image', '/side_image', '/task_success']
    ok_n = all(n in nodes for n in want_nodes)
    ok_t = all(t in topics.split() for t in want_topics)
    print(f'  nodes {want_nodes} present={ok_n}')
    print(f'  topics {want_topics} present={ok_t}')
    results.append(ok_n and ok_t)

    ok = all(results)
    print(f'\n{"ALL CHECKS PASSED" if ok else "FAILURES PRESENT"} '
          f'({sum(results)}/{len(results)})')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
