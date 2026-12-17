"""Board frame geometry, driven by a localization profile. No ROS dependency.

Input: detections as 3D points in the camera frame (metres) and the camera->base transform.
Output: a list of frames to publish. The maths is the former inline code of
BoardLocalization.run_loop, unchanged (including that detection frames carry the board
orientation, which is expressed in the base frame).
"""
from dataclasses import dataclass
from typing import Dict, List, Optional

import numpy as np
from scipy.spatial.transform import Rotation as R


@dataclass
class FrameSpec:
    parent: str
    child: str
    translation: np.ndarray   # 3
    rotation: np.ndarray      # quaternion x y z w


def _rotation_to_quat(rot_3x3):
    return R.from_matrix(rot_3x3).as_quat()


def camera_to_base_matrix(translation, quaternion):
    m = np.identity(4)
    m[:3, :3] = R.from_quat(quaternion).as_matrix()
    m[:3, 3] = translation
    return m


def _need(points, cls, why):
    p = points.get(cls)
    if p is None:
        raise ValueError(f"'{cls}' was not detected but is needed for {why}")
    return np.asarray(p, dtype=float)


def board_pose(profile, cam_points, base_T_cam):
    """Board rotation (3x3) and translation (3) in the base frame."""
    b = profile['board']
    origin_cam = _need(cam_points, b['origin_anchor'], 'the board origin')
    axis_cam = _need(cam_points, b['axis_anchor'], 'the board x axis')

    origin_base = (base_T_cam @ np.append(origin_cam, 1.0))[:3]

    # x axis from the two anchors, flattened to the camera-frame plane (z = 0), as before.
    o = origin_cam.copy()
    a = axis_cam.copy()
    o[2] = 0.0
    a[2] = 0.0
    z_axis = np.array([0.0, 0.0, 1.0])
    x_axis = (a - o) / np.linalg.norm(a - o)
    y_axis = np.cross(z_axis, x_axis)
    y_axis = y_axis / np.linalg.norm(y_axis)

    tilt = R.from_euler('y', b.get('tilt_about_y_deg', 0.0), degrees=True).as_matrix()
    rot = np.array([x_axis, y_axis, z_axis]).T @ tilt
    trans = np.array([origin_base[0], origin_base[1], b['origin_z']])
    return rot, trans


def compute_frames(profile, cam_points: Dict[str, Optional[np.ndarray]], base_T_cam) -> List[FrameSpec]:
    cam_frame = profile['frames']['camera']
    base_frame = profile['frames']['base']
    parents = {'camera': cam_frame, 'base': base_frame}

    rot_board, trans_board = board_pose(profile, cam_points, base_T_cam)
    quat_board = _rotation_to_quat(rot_board)

    orient = profile.get('orientations', {})
    stylus_matrix = np.array(orient.get('stylus_matrix', np.identity(3)), dtype=float)
    quat_stylus = _rotation_to_quat(rot_board @ stylus_matrix.T)

    z_board = rot_board[:, 2]
    y_align = np.array(orient.get('align_y_axis', [-1.0, 0.0, 0.0]), dtype=float)
    x_align = np.cross(y_align, z_board)
    x_align = x_align / np.linalg.norm(x_align)
    quat_align = _rotation_to_quat(np.array([x_align, y_align, z_board]).T)

    quats = {'board': quat_board, 'stylus': quat_stylus, 'align': quat_align}

    frames = [FrameSpec(base_frame, profile['board'].get('frame_name', 'board'), trans_board, quat_board)]

    for f in profile['detected_frames']:
        p = cam_points.get(f['name'])
        if p is None:
            if f.get('optional', False):
                continue
            raise ValueError(f"'{f['name']}' was not detected but its frame is required")
        frames.append(FrameSpec(cam_frame, f['name'], np.asarray(p, dtype=float), quat_board))

    anchor = _need(cam_points, profile['offset_frames']['anchor'], 'the offset frames')
    for f in profile['offset_frames']['frames']:
        pos = rot_board @ np.array(f['offset'], dtype=float) + anchor
        if f.get('z_from'):
            pos[2] = _need(cam_points, f['z_from'], f"frame '{f['name']}'")[2]
        frames.append(FrameSpec(cam_frame, f['name'], pos, quats[f.get('orientation', 'board')]))

    for f in profile.get('fixed_frames', []):
        frames.append(FrameSpec(parents[f['parent']], f['name'],
                                np.array(f['position'], dtype=float),
                                np.array(f['quaternion'], dtype=float)))
    return frames
