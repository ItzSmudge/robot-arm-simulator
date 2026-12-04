#!/usr/bin/env python3
"""
extend_recorder - Data collection node for Extend Robotics VLA project

Records episodes of:
  - JPEG frames from every camera configured in the scene's robot YAML
    (one `observation.<key>_image` column per camera)
  - Joint states from /joint_states
  - Hand command from /hand_cmd
  - EE pose commands from /ee_pose_cmd
  - Ground-truth task success from /task_success (per-frame bool)

The camera list + render resolution are read from the same config sim_node uses,
so the recorder always captures exactly the configured views at their native size.

Output: Parquet file per episode in /robot-arm-simulator/data/. The episode-level
outcome is stored in the schema metadata (`success`, `n_success_frames`).
Images are JPEG-encoded (quality 90) and stored as binary columns.
Decoding: np.frombuffer(row, np.uint8) -> cv2.imdecode(..., cv2.IMREAD_COLOR) -> cv2.cvtColor(..., cv2.COLOR_BGR2RGB)

Controls (via /recorder_cmd topic):
  'start'   - begin recording
  'stop'    - stop and save episode
  'discard' - stop and discard episode
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, DurabilityPolicy, ReliabilityPolicy,
                      HistoryPolicy)
from sensor_msgs.msg import JointState, Image
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, String, Bool

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
import cv2
import json
import os
import threading
import time
from datetime import datetime
from cv_bridge import CvBridge

from extend_sim.scene_builder import load_robot_config

JPEG_QUALITY = 90


class RecorderNode(Node):
    def __init__(self):
        super().__init__('extend_recorder_node')

        self.declare_parameter('scene',       'gripper')
        self.declare_parameter('data_dir',    '/robot-arm-simulator/data')

        self.scene    = self.get_parameter('scene').get_parameter_value().string_value
        self.data_dir = self.get_parameter('data_dir').get_parameter_value().string_value

        # Cameras + render size come from the same robot config sim_node uses, so
        # the recorder captures exactly the configured views at their native size.
        cfg = load_robot_config(self.scene)
        self.cameras = cfg.cameras                  # [{key, name, topic}, …]
        self.img_w   = cfg.render_width
        self.img_h   = cfg.render_height

        os.makedirs(self.data_dir, exist_ok=True)

        self.bridge    = CvBridge()
        self.lock      = threading.Lock()
        self.recording = False

        self._reset_buffers()

        # latest observations (updated by subscriber callbacks)
        self.latest_joints   = None
        self.latest_imgs     = {c['key']: None for c in self.cameras}
        self.latest_hand_cmd = 0.0
        self.latest_ee_cmd   = np.zeros(3, dtype=np.float32)
        self.latest_success  = False

        self.create_subscription(JointState, '/joint_states', self._joint_cb,   10)
        for c in self.cameras:                      # one subscription per camera
            self.create_subscription(
                Image, c['topic'],
                lambda msg, key=c['key']: self._img_cb(msg, key), 10)
        self.create_subscription(Float32,    '/hand_cmd',     self._hand_cb,    10)
        self.create_subscription(Twist,      '/ee_pose_cmd',  self._ee_cb,      10)
        self.create_subscription(Bool,       '/task_success', self._success_cb, 10)
        self.create_subscription(String,     '/recorder_cmd', self._cmd_cb,     10)
        # Domain randomization draw for this episode. Transient-local so a
        # recorder started after the sim still receives the current draw.
        self.domain_json = ''
        self.create_subscription(
            String, '/domain_params', self._domain_cb,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST))

        self.create_timer(0.1, self._record_step)  # 10 Hz

        cam_keys = ', '.join(c['key'] for c in self.cameras)
        self.get_logger().info(f'Recorder ready — scene={self.scene}, '
                               f'cameras=[{cam_keys}] @ {self.img_w}x{self.img_h}')
        self.get_logger().info(f'Data dir: {self.data_dir}')
        self.get_logger().info('Publish to /recorder_cmd: "start" | "stop" | "discard"')

    # ── buffer management ────────────────────────────────────────────────────

    def _reset_buffers(self):
        self.buf_frame_index = []
        self.buf_timestamps  = []
        self.buf_joints      = []
        self.buf_imgs        = {c['key']: [] for c in self.cameras}
        self.buf_ee_cmd      = []
        self.buf_hand_cmd    = []
        self.buf_success     = []

    # ── subscribers ──────────────────────────────────────────────────────────

    def _joint_cb(self, msg: JointState):
        with self.lock:
            self.latest_joints = np.array(msg.position, dtype=np.float32)

    def _img_cb(self, msg: Image, key: str):
        img = self._decode_ros_image(msg)
        if img is not None:
            with self.lock:
                self.latest_imgs[key] = img

    def _decode_ros_image(self, msg: Image):
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
            if img.shape[:2] != (self.img_h, self.img_w):
                img = cv2.resize(img, (self.img_w, self.img_h))
            return img
        except Exception as e:
            self.get_logger().warn(f'Image decode failed: {e}')
            return None

    def _hand_cb(self, msg: Float32):
        with self.lock:
            self.latest_hand_cmd = float(msg.data)

    def _ee_cb(self, msg: Twist):
        with self.lock:
            self.latest_ee_cmd = np.array(
                [msg.linear.x, msg.linear.y, msg.linear.z], dtype=np.float32
            )

    def _success_cb(self, msg: Bool):
        with self.lock:
            self.latest_success = bool(msg.data)

    def _domain_cb(self, msg: String):
        self.domain_json = msg.data or ''

    def _domain_seed(self):
        try:
            return json.loads(self.domain_json).get('seed', -1)
        except Exception:
            return -1

    def _cmd_cb(self, msg: String):
        cmd = msg.data.strip().lower()
        if cmd == 'start':
            self._start_recording()
        elif cmd == 'stop':
            self._stop_recording(save=True)
        elif cmd == 'discard':
            self._stop_recording(save=False)
        else:
            self.get_logger().warn(f'Unknown recorder command: {cmd}')

    # ── recording control ────────────────────────────────────────────────────

    def _start_recording(self):
        with self.lock:
            if self.recording:
                self.get_logger().warn('Already recording!')
                return
            self._reset_buffers()
            self.recording = True
        self.get_logger().info('Recording started.')

    def _stop_recording(self, save: bool):
        with self.lock:
            if not self.recording:
                self.get_logger().warn('Not recording!')
                return
            self.recording = False
        if save and self.buf_joints:
            self._save_episode()
        else:
            self.get_logger().info('Episode discarded.')

    def _record_step(self):
        with self.lock:
            if not self.recording or self.latest_joints is None:
                return

            blank = np.zeros((self.img_h, self.img_w, 3), dtype=np.uint8)
            self.buf_frame_index.append(len(self.buf_frame_index))
            self.buf_timestamps.append(time.time())
            self.buf_joints.append(self.latest_joints.copy())
            for key, img in self.latest_imgs.items():
                self.buf_imgs[key].append(img.copy() if img is not None else blank)
            self.buf_ee_cmd.append(self.latest_ee_cmd.copy())
            self.buf_hand_cmd.append(self.latest_hand_cmd)
            self.buf_success.append(self.latest_success)

    # ── save ─────────────────────────────────────────────────────────────────

    def _encode_jpeg(self, img: np.ndarray) -> bytes:
        """Encode an RGB image to JPEG bytes."""
        bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        _, buf = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        return buf.tobytes()

    def _save_episode(self):
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        fname = os.path.join(
            self.data_dir, f'episode_{self.scene}_{timestamp}.parquet'
        )

        self.get_logger().info(f'Encoding {len(self.buf_joints)} frames…')
        cols = {
            'frame_index':                 pa.array(self.buf_frame_index,                   type=pa.int32()),
            'timestamp':                   pa.array(self.buf_timestamps,                    type=pa.float64()),
            'observation.joint_positions': pa.array([j.tolist() for j in self.buf_joints], type=pa.list_(pa.float32())),
        }
        for key in self.buf_imgs:           # one JPEG column per configured camera
            cols[f'observation.{key}_image'] = pa.array(
                [self._encode_jpeg(img) for img in self.buf_imgs[key]], type=pa.binary())
        cols['action.ee_cmd']   = pa.array([e.tolist() for e in self.buf_ee_cmd], type=pa.list_(pa.float32()))
        cols['action.hand_cmd'] = pa.array(self.buf_hand_cmd,                     type=pa.float32())
        cols['task_success']    = pa.array(self.buf_success,                      type=pa.bool_())
        table = pa.table(cols)

        # Episode outcome: succeeded if the task was satisfied at stop time. The
        # last few frames guard against a 1-frame flicker at the exact stop instant
        # (the success check is already stability-gated, so this is conservative).
        success = bool(any(self.buf_success[-3:]))
        n_success = int(sum(self.buf_success))

        table = table.replace_schema_metadata({
            b'scene':           self.scene.encode(),
            b'timestamp':       timestamp.encode(),
            b'n_frames':        str(len(self.buf_joints)).encode(),
            b'img_width':       str(self.img_w).encode(),
            b'img_height':      str(self.img_h).encode(),
            b'jpeg_quality':    str(JPEG_QUALITY).encode(),
            b'success':         str(success).encode(),
            # Full draw + seed: the seed alone reproduces the scene (draw is a
            # pure function of config+seed), the params make it inspectable
            # without re-running the sim.
            b'domain_params':   (self.domain_json or '{}').encode(),
            b'domain_seed':     str(self._domain_seed()).encode(),
            b'n_success_frames': str(n_success).encode(),
        })

        pq.write_table(table, fname, compression='snappy')

        outcome = 'SUCCESS' if success else 'FAILURE'
        self.get_logger().info(
            f'Episode saved [{outcome}]: {fname} '
            f'({len(self.buf_joints)} steps, {n_success} success frames)'
        )
        self._reset_buffers()


def main(args=None):
    rclpy.init(args=args)
    node = RecorderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
