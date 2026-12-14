#!/usr/bin/env python3
"""Publish the calibration result as a static TF to the camera's optical frame.

parent:=base    base_link -> camera_calib_optical_frame            (camera fixed relative to the base)
parent:=attach  <attach_frame> -> camera_calib_optical_frame       (e.g. arm_right_link_tool0 -> camera;
                the camera then follows that arm if it is re-posed. Needs capture with attach_frame set.)

The frame is the optical frame of the COLOR image (x right, y down, z forward), the same axes as
camera_color_optical_frame. A new frame name is used because the RealSense driver already publishes its own
tree (camera_link -> ... -> camera_color_optical_frame) and a TF frame may have only one parent.
Point coordinates measured in camera_color_optical_frame can be transformed with this frame unchanged.
"""
import rospkg
import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import TransformStamped

if __name__ == '__main__':
    rospy.init_node('publish_calibration')
    default = rospkg.RosPack().get_path('hand_eye_calibration') + '/config/hand_eye_result.yaml'
    with open(rospy.get_param('~file', default)) as f:
        r = yaml.safe_load(f)
    parent = rospy.get_param('~parent', 'base')
    if parent == 'attach':
        if 'attach_frame' not in r:
            raise SystemExit('Result has no attach_frame: capture with attach_frame:=... and recompute.')
        frame, t, q = r['attach_frame'], r['translation_in_attach'], r['quaternion_in_attach']
    else:
        frame, t, q = r['base_frame'], r['translation'], r['quaternion']
    m = TransformStamped()
    m.header.stamp = rospy.Time.now()
    m.header.frame_id = frame
    m.child_frame_id = r['camera_frame']
    m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = t['x'], t['y'], t['z']
    m.transform.rotation.x, m.transform.rotation.y = q['x'], q['y']
    m.transform.rotation.z, m.transform.rotation.w = q['z'], q['w']
    b = tf2_ros.StaticTransformBroadcaster()
    b.sendTransform(m)
    rospy.loginfo('Publishing %s -> %s (method %s, board-on-tool rms %.2f mm)', m.header.frame_id, m.child_frame_id,
                  r['method'], r['quality']['board_on_tool_rms_mm'])
    rospy.spin()
