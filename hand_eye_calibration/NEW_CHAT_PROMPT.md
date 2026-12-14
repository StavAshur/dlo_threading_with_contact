I'm continuing a robotics project and want to restart the camera-to-robot calibration from scratch. Start a session in ~/catkin_ws. First read these files: src/hand_eye_calibration/STATUS.md, src/hand_eye_calibration/README.md and src/project_information.txt (my operations guide).

SETUP
- Yaskawa Motoman SDA10F dual-arm robot ("Yaron"), FS100 controller 192.168.255.3. Ubuntu 24.04 host; ROS 1 Noetic runs in the Distrobox container `noetic` (I call a terminal inside it a "[box]" terminal; the normal Ubuntu terminal is "[host]").
- Intel RealSense D435 on a USB 3 link, driver realsense2_camera. Run it at 1280x720: `roslaunch realsense2_camera rs_camera.launch color_width:=1280 color_height:=720 color_fps:=15` (add `enable_pointcloud:=true` for the point cloud /camera/depth/color/points). Topics: /camera/color/image_raw, /camera/color/camera_info, /camera/depth/image_rect_raw.
- The camera is rigidly mounted on the RIGHT arm, which stays still. A rod with a small red sphere (the DLO tip I want to detect later) will be on the LEFT arm.
- I re-leveled the camera after my last session, so its tilt is unknown. Joint 7 of the right arm was set to about 0 at the pendant.

SAFETY (absolute)
- Never run anything that could move the robot. I jog the robot only at the pendant (teach mode, E-stop within reach). I run every container/ROS command myself and paste you the output. Safety hooks are installed in this project; if one blocks you, stop and tell me, never work around it.

GOAL
- Know the pose of the camera in the robot's TF tree, so positions detected in the camera image can be used by the left arm. The frame the camera is attached to is arm_right_link_tool0 (not arm_right_link_7_t).

WHAT ALREADY EXISTS (package src/hand_eye_calibration, written but never run on the real setup, maybe not committed: check git status)
- Fixed-camera hand-eye calibration with a ChArUco board on the left gripper: capture_poses.py, compute_hand_eye.py, publish_calibration.py, selftest_synthetic.py, launch/capture.launch, publish_calibration.launch.
- Manual method: manual_camera_mount.launch (x y z roll pitch yaw or a quaternion) and a slider tuner scripts/tune_camera_mount.py. In my last session the sliders did NOT move the camera frame in RViz and I never found out why.
- Board: printed ChArUco, DICT_4X4_50, 7x5 squares, square 0.034 m (marker size still to be measured with calipers); config/charuco.yaml; board PDF in config/charuco_board.pdf.
- The scripts need `chmod +x` and `catkin build hand_eye_calibration` in the container if not done yet.

WHAT I WANT NOW
- Restart the process from the beginning. First ask me which method I want: (a) the board calibration (automatic, more accurate, takes longer) or (b) manual by-eye tuning with the point cloud overlaid on the robot model. Then guide me step by step.

HOW TO WORK WITH ME
- I'm learning, so give ONE step at a time with a one- or two-sentence explanation of why, and wait for my output before the next step.
- Say which terminal each command goes in ([box] or [host]) and put each command in its own code block.
- Don't assume I understand TF, quaternions or RViz axes (red = x, green = y, blue = z, the positive direction is the far end of the line). I got confused by angles and axes before, so keep it simple and visual.
- Keep answers short.
