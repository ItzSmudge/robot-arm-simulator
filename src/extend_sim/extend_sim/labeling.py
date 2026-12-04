"""Auto subtask segmentation for pick-and-place episodes.

Labels each frame as one of approach → grasp → transport → place, derived from
ground-truth state (gripper command + object trajectory), not from images. The
boundaries are three causal, first-occurrence events:

    approach  : before the gripper closes
    grasp     : gripper closed, until the object lifts off the ground
    transport : object lifted, until it arrives over the target
    place     : object over the target (descent + release) to the end

Pure function of per-frame signals so it can be unit-tested and reused by the
offline labeling tool (`tools/label_episode.py`). Failed/partial episodes degrade
gracefully — missing events just mean later phases never start (e.g. a never-
grasped attempt stays 'approach').
"""
import numpy as np

SUBTASKS = ('approach', 'grasp', 'transport', 'place')


def _first(mask, start):
    """Index of the first True in mask at/after `start`, else None."""
    if start is None:
        return None
    idx = np.nonzero(np.asarray(mask)[start:])[0]
    return int(idx[0]) + start if idx.size else None


def detect_events(hand_cmd, obj_xyz, target_xy, *, rest_z=0.03,
                  close_thresh=0.5, lift_margin=0.02, arrival_radius=0.08):
    """Return the three boundary frames ``(t_grasp, t_lift, t_place)`` (any None).

    t_grasp : first frame the gripper is commanded closed
    t_lift  : first frame (≥ t_grasp) the object is off the ground
    t_place : first frame (≥ t_lift) the object is over the target
    """
    hand = np.asarray(hand_cmd, dtype=float).reshape(-1)
    obj = np.asarray(obj_xyz, dtype=float).reshape(-1, 3)
    target_xy = np.asarray(target_xy, dtype=float)

    t_grasp = _first(hand > close_thresh, 0)
    t_lift = _first(obj[:, 2] > rest_z + lift_margin, t_grasp)
    dist_xy = np.hypot(obj[:, 0] - target_xy[0], obj[:, 1] - target_xy[1])
    t_place = _first(dist_xy < arrival_radius, t_lift)
    return t_grasp, t_lift, t_place


def labels_from_events(n, t_grasp, t_lift, t_place):
    """Build per-frame labels from boundary frames (used after manual override)."""
    labels = []
    for i in range(n):
        if t_place is not None and i >= t_place:
            labels.append('place')
        elif t_lift is not None and i >= t_lift:
            labels.append('transport')
        elif t_grasp is not None and i >= t_grasp:
            labels.append('grasp')
        else:
            labels.append('approach')
    return labels


def segment(hand_cmd, obj_xyz, target_xy, **kw):
    """Per-frame subtask labels.

    hand_cmd  : (N,)    gripper command, 0 open … 1 closed
    obj_xyz   : (N, 3)  object centre position over time
    target_xy : (2,)    placement target
    """
    n = len(np.asarray(hand_cmd).reshape(-1))
    return labels_from_events(n, *detect_events(hand_cmd, obj_xyz, target_xy, **kw))


def phase_spans(labels):
    """Compress a per-frame label list into ``[(label, start, end_exclusive), …]``."""
    spans = []
    for i, lab in enumerate(labels):
        if spans and spans[-1][0] == lab:
            spans[-1] = (lab, spans[-1][1], i + 1)
        else:
            spans.append((lab, i, i + 1))
    return spans
