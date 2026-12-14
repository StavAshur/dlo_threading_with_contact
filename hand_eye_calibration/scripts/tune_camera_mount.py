#!/usr/bin/env python3
"""Tune the camera pose on the arm BY EYE, with sliders, while watching RViz. PASSIVE: only publishes a TF.

  python3 ~/catkin_ws/src/hand_eye_calibration/scripts/tune_camera_mount.py

Publishes  <parent> -> <child>  (default arm_right_link_tool0 -> camera_link) at 20 Hz from the slider values.
Do NOT run manual_camera_mount.launch at the same time (a frame can only have one parent).

Sliders:  x y z in millimeters (middle = 0), roll/pitch/yaw in degrees (middle = 0).
  roll  = banks the camera around its viewing direction (+ : right side down)
  pitch = tilts the lens up/down                       (+ : lens points lower)
  yaw   = turns the lens left/right                    (+ : to the left)
Keys (click the slider window first):  s = print + save the numbers   q = quit
Initial values can be given as  _x:=0.0 _y:=-0.015 _z:=0.089 _roll_deg:=0 _pitch_deg:=0 _yaw_deg:=-90
"""
import os
import sys

import cv2
import numpy as np
import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import TransformStamped

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
from hand_eye_calibration import utils as U   # noqa: E402


def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


if __name__ == '__main__':
    rospy.init_node('tune_camera_mount')
    parent = rospy.get_param('~parent', 'arm_right_link_tool0')
    child = rospy.get_param('~child', 'camera_link')
    init = dict(
        x=rospy.get_param('~x', 0.0), y=rospy.get_param('~y', -0.015), z=rospy.get_param('~z', 0.089),
        roll=rospy.get_param('~roll_deg', 0.0), pitch=rospy.get_param('~pitch_deg', 0.0),
        yaw=rospy.get_param('~yaw_deg', -90.0))
    win = 'camera mount tuner (s = save, q = quit)'
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 700, 400)
    # trackbars are integer and non-negative: shift so the middle (500 / 1800) means zero
    cv2.createTrackbar('x  [mm]', win, int(round(init['x'] * 1000)) + 500, 1000, lambda v: None)
    cv2.createTrackbar('y  [mm]', win, int(round(init['y'] * 1000)) + 500, 1000, lambda v: None)
    cv2.createTrackbar('z  [mm]', win, int(round(init['z'] * 1000)) + 500, 1000, lambda v: None)
    cv2.createTrackbar('roll  [0.1deg]', win, int(round(init['roll'] * 10)) + 1800, 3600, lambda v: None)
    cv2.createTrackbar('pitch [0.1deg]', win, int(round(init['pitch'] * 10)) + 1800, 3600, lambda v: None)
    cv2.createTrackbar('yaw   [0.1deg]', win, int(round(init['yaw'] * 10)) + 1800, 3600, lambda v: None)

    br = tf2_ros.TransformBroadcaster()

    def values():
        g = lambda n: cv2.getTrackbarPos(n, win)  # noqa: E731
        x, y, z = [(g(n) - 500) / 1000.0 for n in ('x  [mm]', 'y  [mm]', 'z  [mm]')]
        r, p, w = [np.radians((g(n) - 1800) / 10.0) for n in ('roll  [0.1deg]', 'pitch [0.1deg]', 'yaw   [0.1deg]')]
        return x, y, z, r, p, w

    def command(v):
        return ('roslaunch hand_eye_calibration manual_camera_mount.launch x:=%.3f y:=%.3f z:=%.3f '
                'roll:=%.4f pitch:=%.4f yaw:=%.4f' % v)

    rate = rospy.Rate(20)
    while not rospy.is_shutdown():
        v = values()
        x, y, z, r, p, w = v
        q = U.R_to_quat(rpy_to_R(r, p, w))
        m = TransformStamped()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id, m.child_frame_id = parent, child
        m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = x, y, z
        m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z, m.transform.rotation.w = q
        br.sendTransform(m)

        img = np.full((90, 700, 3), 40, np.uint8)
        cv2.putText(img, '%s -> %s' % (parent, child), (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        cv2.putText(img, 'xyz [m] %.3f %.3f %.3f   rpy [deg] %.1f %.1f %.1f' % (
            x, y, z, np.degrees(r), np.degrees(p), np.degrees(w)), (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
            (0, 255, 0), 1)
        cv2.imshow(win, img)
        k = cv2.waitKey(50) & 0xFF
        if k == ord('s'):
            print('\n' + command(v))
            path = os.path.expanduser('~/catkin_ws/calib_data/manual_mount.yaml')
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, 'w') as f:
                yaml.safe_dump(dict(parent=parent, child=child, x=x, y=y, z=z, roll=float(r), pitch=float(p),
                                    yaw=float(w), quaternion=[float(c) for c in q]), f)
            print('saved to', path)
        elif k == ord('q'):
            break
        rate.sleep()
    print('\nFinal:\n' + command(values()))
    cv2.destroyAllWindows()
