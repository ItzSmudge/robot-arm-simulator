"""Differential inverse kinematics for the arm end-effector.

6-DOF damped-least-squares IK over the arm joints. Position and orientation are
solved together so the controller can hold the EE orientation fixed (the default
"orientation lock") while translating — the redundant DOF of a 7-DOF arm is then
resolved by the solver instead of letting the wrist drift, which is what made the
old translation-only IK grasp unreliably.

Pure functions of (model, data) so they can be unit-tested without ROS; see
`tools/test_ik.py`.
"""
import numpy as np
import mujoco


def site_quat(data, site_id):
    """World-frame orientation of a site as a unit quaternion [w,x,y,z]."""
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, data.site_xmat[site_id])
    return q


def orientation_error(data, site_id, target_quat):
    """World-frame rotation vector (axis*angle) rotating the site to ``target_quat``.

    Matches the frame of ``mj_jacSite``'s rotational Jacobian, so it can be used
    directly as the angular part of the IK twist.
    """
    q_cur_inv = np.zeros(4)
    mujoco.mju_negQuat(q_cur_inv, site_quat(data, site_id))
    q_err = np.zeros(4)
    mujoco.mju_mulQuat(q_err, np.asarray(target_quat, dtype=float), q_cur_inv)
    vel = np.zeros(3)
    mujoco.mju_quat2Vel(vel, q_err, 1.0)
    return vel


def diff_ik(model, data, site_id, arm_dof_cols, dpos, drot, lam=0.05):
    """Damped-least-squares joint deltas for a 6-DOF EE twist.

    ``arm_dof_cols`` are the qvel/Jacobian column indices of the arm joints.
    Returns ``dq`` over those columns for the twist ``[dpos(3); drot(3)]``.
    ``Jinv = Jᵀ(JJᵀ + λ²I)⁻¹`` (λ damps motion near singularities).
    """
    jacp = np.zeros((3, model.nv))
    jacr = np.zeros((3, model.nv))
    mujoco.mj_jacSite(model, data, jacp, jacr, site_id)
    J = np.vstack([jacp[:, arm_dof_cols], jacr[:, arm_dof_cols]])  # 6 x n
    twist = np.concatenate([dpos, drot])
    return J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), twist)


# Max lead the position command may hold over the measured joint angle
# (rad). The servo integrates `ctrl += dq`, so whenever the EE cannot follow —
# pressed into the table, a joint on its limit — the command would otherwise
# run away from the arm and release the stored error as a lurch the moment the
# obstruction clears. Sized from measurement: free motion peaks at ~0.31 rad of
# lead, holding a pose against gravity needs ~0.02, and a blocked descent
# reached 1.5 before this clamp existed, and released it as a 242 mm sideways
# swing of the EE. 0.35 sits just above the free-motion peak, so it never
# engages in normal servoing (all three rigs still scan 29/29) and only bounds
# the runaway: the same press-and-release swing drops to 121 mm. Tighter bands
# do cut the swing further, but 0.20 already costs cells at the near edge of
# the workspace.
MAX_TRACK_ERR = 0.35


def integrate_ctrl(ctrl, qpos, dq, jnt_lo, jnt_hi, max_track_err=MAX_TRACK_ERR):
    """Advance position-actuator commands by ``dq``, with anti-windup.

    Returns ``ctrl + dq`` clamped both to the joint limits and to
    ``qpos ± max_track_err`` — the second clamp is the anti-windup: a blocked
    joint stops accumulating command error instead of storing it.
    """
    cmd = np.asarray(ctrl, dtype=float) + np.asarray(dq, dtype=float)
    q = np.asarray(qpos, dtype=float)
    return np.clip(np.clip(cmd, q - max_track_err, q + max_track_err), jnt_lo, jnt_hi)


def clamp_joint_speed(dq, max_dq):
    """Scale ``dq`` (direction preserved) so its largest element ≤ ``max_dq``."""
    scale = max_dq / (np.max(np.abs(dq)) + 1e-9)
    return dq * scale if scale < 1.0 else dq


def integrate_quat(quat, world_rotvec):
    """Rotate ``quat`` by a world-frame rotation vector (axis*angle). Returns a
    new unit quaternion; used to steer the orientation target from teleop deltas."""
    angle = float(np.linalg.norm(world_rotvec))
    if angle < 1e-9:
        return np.array(quat, dtype=float)
    dq = np.zeros(4)
    mujoco.mju_axisAngle2Quat(dq, np.asarray(world_rotvec) / angle, angle)
    out = np.zeros(4)
    mujoco.mju_mulQuat(out, dq, np.asarray(quat, dtype=float))  # world-frame (left) rotation
    mujoco.mju_normalize4(out)
    return out
