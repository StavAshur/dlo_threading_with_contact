# hand_eye_calibration (eye-to-hand: fixed camera, ChArUco board on the gripper)

Passive package: it only listens to the camera and TF. The robot is moved ONLY by you, from the pendant.

## What are we computing?
The camera is fixed in the scene. We want `T_base_camera`: where the camera is, in the robot base frame.
Nobody can measure that precisely by hand, so we let the robot do it: the board is rigidly attached to the
gripper, and at each of ~20 poses we record
- **A**: gripper pose in the base frame (from the robot's joint angles, via TF),
- **B**: board pose in the camera frame (from the image: PnP on the detected ChArUco corners).
Every pose gives one equation `A X = X B`; OpenCV `calibrateHandEye` solves for the constant X from all of them.
(For a FIXED camera the gripper pose is passed inverted, and the result is camera-in-base.)

## Steps
0. **Setup (you).** Board stiffly attached to the gripper (nothing flexes or slides), camera fixed (a tripod or
   clamp that cannot drift). Any shift of either after calibration invalidates it.
1. **Board parameters.** Edit `config/charuco.yaml`: number of squares, square and marker size measured with
   calipers (meters), dictionary `DICT_4X4_50`. Need a new board? `python3 scripts/make_board.py --help`.
   *Why: PnP gives the board pose in meters only if the printed size is right.*
2. **Camera.** Start the D435 (`roslaunch realsense2_camera rs_camera.launch`). Intrinsics come from `camera_info`.
   Set a fixed exposure if you can (`rqt_reconfigure`), to avoid blur and brightness jumps.
3. **Robot state (view only).** `roslaunch motoman_sda10f_support robot_state_visualize_sda10f.launch robot_ip:=192.168.255.3 controller:=fs100`.
   Check in RViz that the model's pose matches the pendant (ROBOT -> CURRENT POSITION).
   *Why: the whole calibration trusts the model's forward kinematics.*
4. **Capture.** `roslaunch hand_eye_calibration capture.launch tool_frame:=arm_left_link_tool0`
   (or `arm_right_link_tool0`, whichever arm holds the board). Jog the robot with the pendant, stop, press SPACE in
   the image window. It refuses to save if the robot is moving, the board is lost, or the reprojection error is high.
5. **Pose variety (the most important part).** 20-25 poses. Keep the whole board in view. Vary the gripper
   orientation by +-30 deg about several different axes, vary the distance and the position in the image
   (center and edges). Avoid just translating: rotations carry the information.
6. **Compute.** `rosrun hand_eye_calibration compute_hand_eye.py ~/catkin_ws/calib_data/<session>`
   It runs all 5 OpenCV methods and prints, for each, how constant the board pose in the gripper frame is.
   That spread (mm / deg) is the quality number. Remove the worst samples if a few stand out.
7. **Publish.** Copy the result to `config/hand_eye_result.yaml`, then
   `roslaunch hand_eye_calibration publish_calibration.launch`. The static TF `base_link -> camera_calib_optical_frame`
   now exists. A 3D point in `camera_color_optical_frame` has the same numbers in `camera_calib_optical_frame`.
8. **Validate (independently).** Capture a few NEW poses and check the printed spread is similar;
   in RViz, see that the camera frame sits where the camera really is. Physical check: jog the tool tip
   to a point the camera sees and compare.

## Realistic accuracy
A few mm. The limits are the D435 depth noise and how well the URDF matches the real robot.
