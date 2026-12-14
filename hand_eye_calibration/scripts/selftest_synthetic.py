#!/usr/bin/env python3
"""Self-test of the calibration math. NO camera, NO robot, NO ROS master needed.

  python3 ~/catkin_ws/src/hand_eye_calibration/scripts/selftest_synthetic.py

We invent a "true" camera pose (in the base frame) and a "true" board pose on the gripper, generate 25 gripper poses,
compute what the camera would have measured, and feed that to compute_hand_eye.py. If the code is right, the
recovered camera pose matches the invented one: ~0 error without noise, a few mm with realistic noise.
"""
import json
import os
import sys
import tempfile

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
sys.path.insert(0, HERE)
from hand_eye_calibration import utils as U   # noqa: E402
import compute_hand_eye                       # noqa: E402

rng = np.random.default_rng(1)


def rand_R(max_deg):
    axis = rng.normal(size=3)
    axis /= np.linalg.norm(axis)
    return cv2.Rodrigues(axis * np.radians(rng.uniform(0, max_deg)))[0]


def T_from(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def run(noise_mm, noise_deg, n=25):
    T_base_cam = T_from(rand_R(120), [0.9, 0.3, 1.1])           # true, unknown to the solver
    T_tool_board = T_from(rand_R(30), [0.00, 0.05, 0.10])       # true, unknown to the solver
    T_base_attach = T_from(rand_R(30), [0.1, -0.3, 0.8])        # a still frame the camera is mounted on
    poses = []
    for i in range(n):
        T_bt = T_from(rand_R(70) @ cv2.Rodrigues(np.array([0, np.pi / 2, 0.0]))[0],
                      np.array([0.5, 0.0, 0.4]) + rng.uniform(-0.15, 0.15, 3))
        T_cb = U.inv_T(T_base_cam) @ T_bt @ T_tool_board        # what the camera would measure
        rv, _ = cv2.Rodrigues(T_cb[:3, :3])
        rv = rv.reshape(3) + rng.normal(0, np.radians(noise_deg), 3)
        tv = T_cb[:3, 3] + rng.normal(0, noise_mm / 1000.0, 3)
        poses.append(dict(index=i, image='', T_base_tool=T_bt.tolist(), T_base_attach=T_base_attach.tolist(),
                          rvec=rv.tolist(), tvec=tv.tolist(), n_corners=24, rms=0.1))
    d = tempfile.mkdtemp(prefix='hec_selftest_')
    with open(os.path.join(d, 'poses.json'), 'w') as f:
        json.dump(dict(base_frame='base_link', tool_frame='tool', attach_frame='attach', board={}, K=None, D=None,
                       image_size=None, poses=poses), f)
    sys.argv = ['compute_hand_eye.py', d]
    compute_hand_eye.main()
    with open(os.path.join(d, 'hand_eye_result.yaml')) as f:
        r = yaml.safe_load(f)
    t = r['translation']
    q = r['quaternion']
    T = T_from(U.quat_to_R(q['x'], q['y'], q['z'], q['w']), [t['x'], t['y'], t['z']])
    terr = np.linalg.norm(T[:3, 3] - T_base_cam[:3, 3]) * 1000
    rerr = U.rot_angle_deg(T_base_cam[:3, :3].T @ T[:3, :3])
    # attach-frame result must equal inv(T_base_attach) @ T_base_cam
    ta = r['translation_in_attach']
    expect = (U.inv_T(T_base_attach) @ T_base_cam)[:3, 3]
    aerr = np.linalg.norm(np.array([ta['x'], ta['y'], ta['z']]) - expect) * 1000
    return terr, rerr, aerr


if __name__ == '__main__':
    ok = True
    for noise_mm, noise_deg, tol_mm, tol_deg in [(0.0, 0.0, 0.1, 0.05), (1.0, 0.2, 6.0, 1.0)]:
        print('\n================ noise: %.1f mm, %.1f deg ================' % (noise_mm, noise_deg))
        terr, rerr, aerr = run(noise_mm, noise_deg)
        good = terr < tol_mm and rerr < tol_deg
        ok &= good
        print('\n>>> camera position error %.3f mm (limit %.1f), rotation error %.3f deg (limit %.2f), '
              'in-attach-frame error %.3f mm  ->  %s' % (terr, tol_mm, rerr, tol_deg, aerr, 'PASS' if good else 'FAIL'))
    print('\nSELF-TEST', 'PASSED' if ok else 'FAILED')
    sys.exit(0 if ok else 1)
