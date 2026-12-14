# Where we stopped (2026-11-23)

## Goal
Tell the software where the RealSense D435 is on the **right arm** (the arm stays still), so the tip detector's
positions can be turned into robot coordinates for the **left arm** (which will carry the rod).
Decision: do it **manually, by eye**, not with the calibration. The calibration code (capture_poses,
compute_hand_eye, publish_calibration) is written and kept as a fallback if the manual result is not accurate enough.

## Facts established
- The relevant frame is **arm_right_link_tool0** (arm_right_link_7_t has the same origin, x/y flipped).
- Right-arm joint 7 was turned to ~0 (0.4 deg) at the pendant. The camera was then re-leveled, so its tilt is unknown.
- Before re-leveling: the camera looked at the floor along the flange's NEGATIVE green (-y) axis.
  Ruler offsets then: x 0, y -1.5 cm, z +8.9 cm along the flange axes (RE-MEASURE after the re-leveling).
- The quaternion read in RViz from the TF entry of arm_right_link_tool0 is the flange orientation in base_link,
  NOT the camera's orientation. Do not use it as the camera mount.
- The ChArUco board (7x5, 35 mm squares, DICT_4X4_50) is printed, detection works (at 1.3 m / 640x480 only 8-16 of 24
  corners: use 1280x720 and bring the board closer). The board is only needed for the calibration fallback.
- Colors in RViz: red = x, green = y, blue = z. Each line starts at the origin and the positive direction is the far end.

## The manual method (what to do)
1. Container terminals. Camera with point cloud:
     roslaunch realsense2_camera rs_camera.launch color_width:=1280 color_height:=720 color_fps:=15 enable_pointcloud:=true
2. Robot state (view only):
     roslaunch motoman_sda10f_support robot_state_visualize_sda10f.launch robot_ip:=192.168.255.3 controller:=fs100
3. RViz: Fixed Frame base_link, RobotModel, TF (frames arm_right_link_tool0, camera_link, camera_color_optical_frame),
   PointCloud2 /camera/depth/color/points (Style Points, size ~0.005).
4. With the pendant (teach mode), put the left arm in the camera's view (reference to match).
5. Sliders: python3 ~/catkin_ws/src/hand_eye_calibration/scripts/tune_camera_mount.py _x:=0.0 _y:=-0.015 _z:=0.089 _yaw_deg:=-90
   Position first (camera frame on the real camera), then pitch/roll until the floor cloud is level, then yaw until the
   left arm's cloud overlaps its model. Press s: it prints the final manual_camera_mount.launch command.
6. Afterwards use that launch command (never together with the tuner: a frame has only one parent).

## Open problem (resume here)
The sliders did NOT move the camera frame in RViz. Checks to run (all read-only):
1. rosrun tf tf_echo arm_right_link_tool0 camera_link   (numbers must change while dragging a slider)
2. rosnode list   (stop any leftover manual_camera_mount / static_frame_* node)
3. In RViz TF display > Frames > camera_link: Parent must be arm_right_link_tool0; try Reset.

## Not done / loose ends
- Scripts need chmod +x and `catkin build hand_eye_calibration` if not done yet. Nothing here is committed to git.
- The scripts were never run on the real setup (the self-test selftest_synthetic.py is untested too).
- Safety: Claude never moves the robot. All jogging is done by the user at the pendant.
