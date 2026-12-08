#!/usr/bin/env python3
"""Quick check: does the camera detect the ChArUco board? Needs only the camera (no robot, no TF).

  python3 ~/catkin_ws/src/hand_eye_calibration/scripts/test_detection.py      (camera must be running)

Window shows the detected markers/corners and an axis on the board. Press q to quit.
The printed square size does not matter for this test (only for the real calibration).
"""
import os
import sys

import cv2
import numpy as np
import rospy
import yaml
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))     # works without building the package
from hand_eye_calibration import utils as U             # noqa: E402

state = dict(frame=None, K=None, D=None)


def on_image(msg):
    state['frame'] = CvBridge().imgmsg_to_cv2(msg, 'bgr8')


def on_info(msg):
    state['K'] = np.array(msg.K, dtype=float).reshape(3, 3)
    state['D'] = np.array(msg.D, dtype=float) if len(msg.D) else np.zeros(5)


if __name__ == '__main__':
    rospy.init_node('test_detection', anonymous=True)
    with open(os.path.join(HERE, '..', 'config', 'charuco.yaml')) as f:
        cfg = yaml.safe_load(f)['board']
    det = U.BoardDetector(cfg)
    print('OpenCV %s, board %dx%d squares, %s' % (cv2.__version__, cfg['squares_x'], cfg['squares_y'],
                                                  cfg['dictionary']))
    rospy.Subscriber('/camera/color/image_raw', Image, on_image, queue_size=1, buff_size=2 ** 24)
    rospy.Subscriber('/camera/color/camera_info', CameraInfo, on_info, queue_size=1)
    cv2.namedWindow('board detection (q = quit)', cv2.WINDOW_NORMAL)
    last = 0.0
    while not rospy.is_shutdown():
        fr = state['frame']
        if fr is None or state['K'] is None:
            cv2.waitKey(100)
            continue
        vis = fr.copy()
        res = det.detect(cv2.cvtColor(fr, cv2.COLOR_BGR2GRAY), state['K'], state['D'])
        det.draw(vis, res, state['K'], state['D'])
        if res is None:
            txt, col = 'board NOT detected', (0, 0, 255)
        else:
            R = U.rvec_tvec_to_T(res['rvec'], res['tvec'])[:3, :3]
            tilt = np.degrees(np.arccos(min(1.0, abs(R[2, 2]))))
            txt = '%d corners, rms %.2f px, dist %.2f m, tilt %.0f deg' % (
                res['n'], res['rms'], np.linalg.norm(res['tvec']), tilt)
            col = (0, 255, 0) if res['rms'] < 1.5 else (0, 165, 255)
        cv2.putText(vis, txt, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, col, 2)
        cv2.imshow('board detection (q = quit)', vis)
        if rospy.get_time() - last > 1.0:
            last = rospy.get_time()
            print(txt)
        if cv2.waitKey(30) & 0xFF == ord('q'):
            break
    cv2.destroyAllWindows()
