#!/usr/bin/env python3
"""Run the whole regression suite and print a pass/fail summary.

    docker exec -it extend_robotics bash
    source /opt/ros/humble/setup.bash
    source /robot-arm-simulator/install/setup.bash
    python3 /robot-arm-simulator/tools/run_all_tests.py            # everything
    python3 /robot-arm-simulator/tools/run_all_tests.py --quick    # skip slow scans
    python3 /robot-arm-simulator/tools/run_all_tests.py -k orient  # name filter

Some tests need a live node, so this brings one up and tears it down around
them. Every test needs exclusive use of the sim (the single-instance guard), so
they run serially with a cleanup between — never in parallel.

NOTE: keep this a *file*. A process whose own cmdline contains the sim_node
path matches its own `ps` scan and SIGKILLs itself.
"""
import argparse
import os
import signal
import subprocess
import sys
import time

TOOLS   = os.path.dirname(os.path.abspath(__file__))
PATTERN = 'extend_sim/sim' + '_node'   # split so this file's cmdline can't match

# (name, script, needs, slow, args) — `needs` is a node to bring up first.
# The grasp scan runs once per robot rig; each is its own asserted baseline.
TESTS = [
    ('ik',           'test_ik.py',            None,            False, []),
    ('hold',         'test_hold.py',          None,            False, []),
    ('task',         'test_task.py',          None,            False, []),
    ('labeling',     'test_labeling.py',      None,            False, []),
    ('realtime',     'test_realtime.py',      None,            False, []),
    ('domain_rand',  'test_domain_rand.py',   None,            False, []),
    ('orient',       'test_orient_runtime.py', 'sim_node',     False, []),
    ('recorder',     'test_recorder.py',      'recorder_node', False, []),
    ('launch_guard', 'test_launch_guard.py',  None,            True,  []),
    ('grasp',        'test_grasp.py',         None,            True,  []),
    ('grasp_ur5e',   'test_grasp.py',         None,            True,  ['--scene', 'ur5e']),
    ('grasp_xarm7_robotiq', 'test_grasp.py',  None,            True,
     ['--scene', 'xarm7_robotiq']),
    ('grasp_panda_robotiq', 'test_grasp.py',  None,            True,
     ['--scene', 'panda_robotiq']),
]


def sim_pids():
    out = subprocess.run(['ps', '-eo', 'pid,cmd'], capture_output=True, text=True).stdout
    pids = []
    for line in out.splitlines():
        if (PATTERN in line or 'extend_recorder/recorder_node' in line) \
                and 'run_all_tests' not in line:
            pid = int(line.split()[0])
            if pid != os.getpid():
                pids.append(pid)
    return pids


def cleanup():
    """Clear any node left over from a previous test (or a crashed run)."""
    for pid in sim_pids():
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    time.sleep(2)


def start_node(kind):
    if kind == 'sim_node':
        p = subprocess.Popen(['ros2', 'run', 'extend_sim', 'sim_node'],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(10)   # model build + settle before it accepts commands
    else:
        os.makedirs('/tmp/rec_test', exist_ok=True)
        p = subprocess.Popen(
            ['ros2', 'run', 'extend_recorder', 'recorder_node',
             '--ros-args', '-p', 'data_dir:=/tmp/rec_test'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(6)
    return p


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--quick', action='store_true', help='skip the slow full scans')
    ap.add_argument('-k', metavar='SUBSTR', help='only tests whose name contains SUBSTR')
    args = ap.parse_args()

    selected = [t for t in TESTS
                if not (args.quick and t[3])
                and (args.k is None or args.k in t[0])]
    if not selected:
        print('no tests matched'); return 1

    results = []
    for name, script, needs, _slow, extra in selected:
        print(f'\n{"=" * 70}\n>>> {name}  ({script})\n{"=" * 70}', flush=True)
        cleanup()
        helper = start_node(needs) if needs else None
        t0 = time.perf_counter()
        try:
            r = subprocess.run([sys.executable, os.path.join(TOOLS, script)] + extra,
                               timeout=900)
            rc = r.returncode
        except subprocess.TimeoutExpired:
            print('TIMEOUT')
            rc = 124
        dt = time.perf_counter() - t0
        if helper:
            helper.kill()
        results.append((name, rc, dt))

    cleanup()

    print(f'\n{"=" * 70}\nSUMMARY\n{"=" * 70}')
    for name, rc, dt in results:
        print(f'  {"PASS" if rc == 0 else f"FAIL (rc={rc})":<14} {name:<14} {dt:6.1f}s')
    n_ok = sum(1 for _, rc, _ in results if rc == 0)
    print(f'\n{n_ok}/{len(results)} passed')
    return 0 if n_ok == len(results) else 1


if __name__ == '__main__':
    sys.exit(main())
