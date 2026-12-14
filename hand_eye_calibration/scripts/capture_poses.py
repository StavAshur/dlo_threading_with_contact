#!/usr/bin/env python3
"""Collect calibration samples. PASSIVE: only listens to the camera and TF, never commands the robot.

You move the robot by hand (pendant, teach mode). At each pose, hold still and press SPACE:
  - the camera image is checked for the ChArUco board (board pose in the camera frame = "B" measurement)
  - TF gives the gripper pose in the robot base frame (= "A" measurement)
Both are saved to <out_dir>/<session>/poses.json (+ the raw image).

Keys (click the image window first):  SPACE = save sample   u = undo last   q = quit
"""
import json
import os
import time

import cv2
import numpy as np
import rospy
import tf2_ros
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image

from hand_eye_calibration import utils as U


class Capture(object):
    def __init__(self):
        self.cfg = rospy.get_param('~board')
        self.base = rospy.get_param('~base_frame', 'base_link')
        self.tool = rospy.get_param('~tool_frame')   # required: which arm's tool frame holds the board
        # optional: frame the camera is rigidly mounted on (e.g. arm_right_link_tool0). Its pose is recorded too,
        # so the result can also be expressed relative to it (camera follows that arm if it is re-posed)
        self.attach = rospy.get_param('~attach_frame', '')
        img_topic = rospy.get_param('~image_topic', '/camera/color/image_raw')
        info_topic = rospy.get_param('~info_topic', '/camera/color/camera_info')
        out_dir = os.path.expanduser(rospy.get_param('~out_dir', '~/catkin_ws/calib_data'))
        session = rospy.get_param('~session', '') or time.strftime('%Y%m%d_%H%M%S')
        self.dir = os.path.join(out_dir, session)
        os.makedirs(self.dir, exist_ok=True)
        self.json_path = os.path.join(self.dir, 'poses.json')

        self.det = U.BoardDetector(self.cfg)
        self.max_rms = float(self.cfg.get('max_reproj_rms', 1.5))
        self.bridge = CvBridge()
        self.frame = None
        self.K = None
        self.D = None
        self.size = None

        self.data = dict(base_frame=self.base, tool_frame=self.tool, attach_frame=self.attach, board=self.cfg,
                         K=None, D=None,
                         image_size=None, poses=[])
        if os.path.exists(self.json_path):                 # resume an existing session
            with open(self.json_path) as f:
                self.data = json.load(f)
            rospy.loginfo('Resuming session with %d poses', len(self.data['poses']))

        self.tfbuf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tfbuf)
        rospy.Subscriber(img_topic, Image, self.on_image, queue_size=1, buff_size=2 ** 24)
        rospy.Subscriber(info_topic, CameraInfo, self.on_info, queue_size=1)
        rospy.loginfo('Saving to %s   base=%s  tool=%s', self.dir, self.base, self.tool)

    def on_info(self, msg):
        self.K = np.array(msg.K, dtype=float).reshape(3, 3)
        self.D = np.array(msg.D, dtype=float) if len(msg.D) else np.zeros(5)
        self.size = [msg.width, msg.height]

    def on_image(self, msg):
        self.frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')

    def lookup_T_base_tool(self, frame=None):
        t = self.tfbuf.lookup_transform(self.base, frame or self.tool, rospy.Time(0), rospy.Duration(1.0))
        if (rospy.Time.now() - t.header.stamp).to_sec() > 1.0:
            raise RuntimeError('TF is stale: is robot_state_visualize running?')
        tr, q = t.transform.translation, t.transform.rotation
        T = np.eye(4)
        T[:3, :3] = U.quat_to_R(q.x, q.y, q.z, q.w)
        T[:3, 3] = [tr.x, tr.y, tr.z]
        return T

    def save_sample(self):
        # 1. the robot must be standing still: compare the gripper pose before and after a short wait
        try:
            T1 = self.lookup_T_base_tool()
            time.sleep(0.5)
            frame = self.frame.copy()
            T2 = self.lookup_T_base_tool()
            T_att = self.lookup_T_base_tool(self.attach) if self.attach else None
        except Exception as e:  # noqa
            rospy.logwarn('NOT saved: %s', e)
            return
        dt = np.linalg.norm(T1[:3, 3] - T2[:3, 3]) * 1000
        da = U.rot_angle_deg(T1[:3, :3].T @ T2[:3, :3])
        if dt > 0.5 or da > 0.05:
            rospy.logwarn('NOT saved: robot is moving (%.2f mm, %.3f deg). Hold still and press SPACE again.', dt, da)
            return
        # 2. the board must be detected well
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        res = self.det.detect(gray, self.K, self.D)
        if res is None:
            rospy.logwarn('NOT saved: board not detected (or too few corners).')
            return
        if res['rms'] > self.max_rms:
            rospy.logwarn('NOT saved: reprojection error %.2f px > %.2f px.', res['rms'], self.max_rms)
            return
        # 3. save
        idx = len(self.data['poses'])
        img_name = 'img_%02d.png' % idx
        cv2.imwrite(os.path.join(self.dir, img_name), frame)
        self.data['K'] = self.K.tolist()
        self.data['D'] = self.D.tolist()
        self.data['image_size'] = self.size
        self.data['poses'].append(dict(
            index=idx, image=img_name, T_base_tool=T2.tolist(),
            T_base_attach=None if T_att is None else T_att.tolist(), rvec=res['rvec'].tolist(),
            tvec=res['tvec'].tolist(), n_corners=res['n'], rms=res['rms']))
        self._write()
        R = U.rvec_tvec_to_T(res['rvec'], res['tvec'])[:3, :3]
        tilt = float(np.degrees(np.arccos(min(1.0, abs(R[2, 2])))))
        rospy.loginfo('SAVED #%d: %d corners, rms %.2f px, board %.2f m away, tilt %.0f deg   (total %d)',
                      idx, res['n'], res['rms'], float(np.linalg.norm(res['tvec'])), tilt, idx + 1)

    def undo(self):
        if not self.data['poses']:
            return
        p = self.data['poses'].pop()
        try:
            os.remove(os.path.join(self.dir, p['image']))
        except OSError:
            pass
        self._write()
        rospy.loginfo('Removed last sample. Total %d', len(self.data['poses']))

    def _write(self):
        with open(self.json_path, 'w') as f:
            json.dump(self.data, f, indent=1)

    def run(self):
        win = 'hand-eye capture  (SPACE save, u undo, q quit)'
        cv2.namedWindow(win, cv2.WINDOW_NORMAL)
        while not rospy.is_shutdown():
            frame = self.frame
            if frame is None or self.K is None:
                cv2.waitKey(100)
                continue
            vis = frame.copy()
            res = self.det.detect(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), self.K, self.D)
            self.det.draw(vis, res, self.K, self.D)
            if res is None:
                msg, col = 'board NOT found', (0, 0, 255)
            elif res['rms'] > self.max_rms:
                msg, col = 'board found, but rms %.2f px too high' % res['rms'], (0, 165, 255)
            else:
                msg, col = 'OK: %d corners, rms %.2f px' % (res['n'], res['rms']), (0, 255, 0)
            cv2.putText(vis, '%s   saved: %d' % (msg, len(self.data['poses'])), (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, col, 2)
            cv2.imshow(win, vis)
            k = cv2.waitKey(30) & 0xFF
            if k == ord(' '):
                self.save_sample()
            elif k == ord('u'):
                self.undo()
            elif k == ord('q'):
                break
        cv2.destroyAllWindows()
        rospy.loginfo('Session saved in %s  (%d poses)', self.dir, len(self.data['poses']))


if __name__ == '__main__':
    rospy.init_node('capture_poses')
    Capture().run()
