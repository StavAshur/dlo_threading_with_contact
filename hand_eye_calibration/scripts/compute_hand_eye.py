#!/usr/bin/env python3
"""Compute the camera pose in the robot base frame (eye-to-hand) from a capture session.

usage:  rosrun hand_eye_calibration compute_hand_eye.py <session_dir> [--method PARK] [--out file.yaml]

Theory (eye-to-hand): the camera is fixed, the board is rigidly attached to the gripper.
  A_i = pose of the gripper in the base frame   (from the robot, via TF)
  B_i = pose of the board in the camera frame   (from the image, via PnP)
OpenCV's calibrateHandEye solves for X in the classic AX = XB. For a FIXED camera we hand it the INVERSE
of the gripper pose (base->gripper) and it returns the camera pose in the base frame, T_base_camera.

Self-check: the board is rigid on the gripper, so  inv(T_base_tool_i) * T_base_cam * T_cam_board_i
must be the same matrix for every pose i. How much it varies is the quality measure we print.
"""
import argparse
import json
import os

import cv2
import numpy as np
import yaml

from hand_eye_calibration import utils as U

METHODS = {
    'TSAI': cv2.CALIB_HAND_EYE_TSAI,
    'PARK': cv2.CALIB_HAND_EYE_PARK,
    'HORAUD': cv2.CALIB_HAND_EYE_HORAUD,
    'ANDREFF': cv2.CALIB_HAND_EYE_ANDREFF,
    'DANIILIDIS': cv2.CALIB_HAND_EYE_DANIILIDIS,
}


def consistency(T_base_cam, T_base_tool, T_cam_board):
    """Spread of the board pose in the tool frame over all samples (should be ~0 for a perfect calibration)."""
    Ts = [U.inv_T(Tbt) @ T_base_cam @ Tcb for Tbt, Tcb in zip(T_base_tool, T_cam_board)]
    ts = np.array([T[:3, 3] for T in Ts])
    t_mean = ts.mean(axis=0)
    t_res = np.linalg.norm(ts - t_mean, axis=1) * 1000           # mm, per sample
    R_mean = U.mean_rotation([T[:3, :3] for T in Ts])
    r_res = np.array([U.rot_angle_deg(R_mean.T @ T[:3, :3]) for T in Ts])   # deg, per sample
    return dict(t_rms_mm=float(np.sqrt(np.mean(t_res ** 2))), r_rms_deg=float(np.sqrt(np.mean(r_res ** 2))),
                t_res=t_res, r_res=r_res, t_mean=t_mean, R_mean=R_mean)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('session')
    ap.add_argument('--method', default='', help='TSAI|PARK|HORAUD|ANDREFF|DANIILIDIS (default: best consistency)')
    ap.add_argument('--out', default='')
    a = ap.parse_args()

    with open(os.path.join(os.path.expanduser(a.session), 'poses.json')) as f:
        data = json.load(f)
    poses = data['poses']
    n = len(poses)
    print('%d samples, base=%s tool=%s' % (n, data['base_frame'], data['tool_frame']))
    if n < 3:
        raise SystemExit('Need at least 3 samples (aim for 20+).')
    if n < 12:
        print('WARNING: only %d samples. 20+ with varied orientations gives a trustworthy result.' % n)

    T_base_tool = [np.array(p['T_base_tool']) for p in poses]
    T_cam_board = [U.rvec_tvec_to_T(p['rvec'], p['tvec']) for p in poses]

    # --- are the orientations varied enough? (the solver needs rotations about at least 2-3 different axes)
    rel = []
    for T in T_base_tool[1:]:
        rv, _ = cv2.Rodrigues(T_base_tool[0][:3, :3].T @ T[:3, :3])
        rel.append(rv.reshape(3))
    s = np.linalg.svd(np.array(rel), compute_uv=False)
    print('rotation diversity (singular values of relative rotations, rad): %s' % np.round(s, 2))
    if len(s) >= 3 and s[2] < 0.2 * s[0]:
        print('WARNING: little rotation about a third axis. Add poses with more varied tilts/spins of the gripper.')

    # --- OpenCV wants gripper2base. For a FIXED camera we give it base2gripper (the inverse) instead.
    R_g, t_g, R_t, t_t = [], [], [], []
    for Tbt, Tcb in zip(T_base_tool, T_cam_board):
        Tinv = U.inv_T(Tbt)
        R_g.append(Tinv[:3, :3])
        t_g.append(Tinv[:3, 3].reshape(3, 1))
        R_t.append(Tcb[:3, :3])
        t_t.append(Tcb[:3, 3].reshape(3, 1))

    results = {}
    print('\n%-11s %-34s %-11s %-11s' % ('method', 'camera position in base (x y z, m)', 'board-on-tool', 'spread'))
    for name, m in METHODS.items():
        try:
            R, t = cv2.calibrateHandEye(R_g, t_g, R_t, t_t, method=m)
        except cv2.error as e:  # noqa
            print('%-11s failed: %s' % (name, str(e).splitlines()[0]))
            continue
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = t.reshape(3)
        c = consistency(T, T_base_tool, T_cam_board)
        results[name] = (T, c)
        print('%-11s %-34s %6.2f mm    %6.2f deg' % (name, np.round(T[:3, 3], 4), c['t_rms_mm'], c['r_rms_deg']))

    if not results:
        raise SystemExit('All methods failed.')
    name = a.method.upper() or min(results, key=lambda k: results[k][1]['t_rms_mm'])
    T, c = results[name]
    print('\nUsing %s.' % name)
    worst = np.argsort(-c['t_res'])[:3]
    print('Worst samples (mm off): ' + ', '.join('#%d: %.1f' % (i, c['t_res'][i]) for i in worst) +
          '   <- consider removing these (key "u" at capture time, or delete from poses.json) and re-run')
    print('Agreement between methods (camera position spread): %.1f mm' %
          (1000 * np.linalg.norm(np.std([r[0][:3, 3] for r in results.values()], axis=0))))
    print('Board position in the tool frame (estimated for free): %s m' % np.round(c['t_mean'], 4))

    q = U.R_to_quat(T[:3, :3])
    out = dict(base_frame=data['base_frame'], camera_frame='camera_calib_optical_frame', method=name,
               translation=dict(x=float(T[0, 3]), y=float(T[1, 3]), z=float(T[2, 3])),
               quaternion=dict(x=float(q[0]), y=float(q[1]), z=float(q[2]), w=float(q[3])),
               quality=dict(samples=n, board_on_tool_rms_mm=c['t_rms_mm'], board_on_tool_rms_deg=c['r_rms_deg']),
               tool_frame=data['tool_frame'],
               board_in_tool=dict(x=float(c['t_mean'][0]), y=float(c['t_mean'][1]), z=float(c['t_mean'][2])))
    # --- optional: also express the camera relative to the frame it is mounted on (e.g. the right arm's tool0).
    # Valid only if the camera is rigid on that frame. The result then stays correct if that arm is re-posed.
    att = [np.array(p['T_base_attach']) for p in poses if p.get('T_base_attach')]
    if att:
        moved = max(np.linalg.norm(Ta[:3, 3] - att[0][:3, 3]) for Ta in att) * 1000
        if moved > 1.0:
            print('WARNING: %s moved %.1f mm during capture; it should stay still. Result in its frame is unreliable.'
                  % (data['attach_frame'], moved))
        T_ac = U.inv_T(att[0]) @ T
        qa = U.R_to_quat(T_ac[:3, :3])
        out['attach_frame'] = data['attach_frame']
        out['translation_in_attach'] = dict(x=float(T_ac[0, 3]), y=float(T_ac[1, 3]), z=float(T_ac[2, 3]))
        out['quaternion_in_attach'] = dict(x=float(qa[0]), y=float(qa[1]), z=float(qa[2]), w=float(qa[3]))
        print('Camera pose in %s: %s m' % (data['attach_frame'], np.round(T_ac[:3, 3], 4)))
    for path in filter(None, [a.out, os.path.join(os.path.expanduser(a.session), 'hand_eye_result.yaml')]):
        with open(os.path.expanduser(path), 'w') as f:
            yaml.safe_dump(out, f, default_flow_style=False)
        print('Wrote', path)


if __name__ == '__main__':
    main()
