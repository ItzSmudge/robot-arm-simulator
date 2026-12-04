#!/usr/bin/env python3
"""Verify success-aware recording: feed the recorder synthetic /joint_states and
/task_success, record an episode where success flips True partway, then read the
Parquet back and check the per-frame column + episode metadata.

Run with a recorder_node up writing to /tmp/rec_test:
    ros2 run extend_recorder recorder_node --ros-args -p data_dir:=/tmp/rec_test &
    python3 /robot-arm-simulator/tools/test_recorder.py
"""
import glob
import os
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
import pyarrow.parquet as pq

DATA_DIR = '/tmp/rec_test'


class Feeder(Node):
    def __init__(self):
        super().__init__('rec_feeder')
        self.js = self.create_publisher(JointState, '/joint_states', 10)
        self.ts = self.create_publisher(Bool, '/task_success', 10)
        self.cmd = self.create_publisher(String, '/recorder_cmd', 10)

    def tick(self, success):
        m = JointState(); m.name = ['joint1']; m.position = [0.1]
        self.js.publish(m)
        self.ts.publish(Bool(data=success))

    def spin(self, s):
        t = time.time()
        while time.time() - t < s:
            rclpy.spin_once(self, timeout_sec=0.02)


def main():
    os.makedirs(DATA_DIR, exist_ok=True)
    for f in glob.glob(f'{DATA_DIR}/*.parquet'):
        os.remove(f)
    rclpy.init()
    f = Feeder()
    f.spin(1.0)
    f.cmd.publish(String(data='start')); f.spin(0.3)
    for _ in range(15):                     # ~1.5 s, success stays False
        f.tick(False); f.spin(0.1)
    for _ in range(10):                     # ~1.0 s, success True (task done)
        f.tick(True); f.spin(0.1)
    f.cmd.publish(String(data='stop')); f.spin(1.5)
    rclpy.shutdown()

    files = sorted(glob.glob(f'{DATA_DIR}/*.parquet'))
    if not files:
        print('FAIL: no episode written'); return 1
    t = pq.read_table(files[-1])
    md = {k.decode(): v.decode() for k, v in t.schema.metadata.items()}
    col = t.column('task_success').to_pylist()
    print(f'columns: {t.column_names}')
    print(f'task_success frames: {sum(col)}/{len(col)} True')
    print(f'metadata success={md.get("success")} n_success_frames={md.get("n_success_frames")}')

    ok = ('task_success' in t.column_names
          and md.get('success') == 'True'
          and int(md.get('n_success_frames', 0)) > 0
          and any(col) and not all(col))   # both True and False present
    print('\nRESULT:', 'success-aware recording works ✓' if ok else 'FAILED')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
