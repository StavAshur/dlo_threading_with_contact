# Context: motion primitives + data collection for the RSS 2027 paper

Read this file at the start of every session that builds packages for data collection, the motion
primitives, ground-truth labeling, or the learning pipeline. Built on 2026-12-14 from the current
`paper_rss2027/` sources (`main.tex`, `sections/1..5`; `6_conclusion.tex` is not included in the build) and
from the hardware notes (`src/README.md`, `src/project_information.txt`, `src/hand_eye_calibration/README.md`,
`env/README.md`). This replaces an earlier version that was built from outdated .tex files.
**The paper is a moving draft. If Stav says something different in a session, Stav wins; say so, so this
file gets updated.** Update this file only after the user confirms a decision.

Starter prompt for a new session:
> Read ~/catkin_ws/src/rss2027_data_collection_context.md first. Today's task: <task>.

---

## 0. ROBOT SAFETY: read before writing or running anything

From `~/catkin_ws/CLAUDE.md` and `~/.claude/CLAUDE.md`. It applies to you and to every subagent, workflow,
scheduled task or other session you start; repeat it in every brief you write.

**Claude must NEVER run any command that could cause the robot to move, in any way, directly or
indirectly.** That includes any program, script, launch file, node, container command or one-liner that
calls (even through several layers) something that moves the robot. If a command might move it, or you
are not sure, do not run it: say what you wanted to run and why, and let the user run it in their own
terminal. If a hook or permission rule blocks a command, stop. Do not rephrase, wrap, split, encode or
script around it, and never edit `~/.claude/` settings or hooks, `/etc/claude-code`, `env/safety/` or any
CLAUDE.md. Details: `env/safety/SAFETY.md`; the only allowed ROS execution is in
`env/safety/robot_allowlist.txt` (simulation demo on an isolated ROS master, ping, build scripts).

What this means for this project:
- **You write code; the user runs it on the robot.** Writing, reading and reviewing motion code is fine.
  Executing it against the real robot, or running anything that could reach the real controller, is not.
  The same goes for any MoveIt / MoveGroup code, even "just planning".
- Code you write must be safe by construction, because it will run near a real arm and a stiff rod:
  bounded displacement per primitive, speed limit, force abort at `f_max`, a `dry_run` mode that only logs
  the intended path without commanding it, explicit user confirmation before the first motion, nothing that
  moves at node start-up, and abort on loss of the F/T or joint-state stream.
- The user keeps the E-stop within reach. Software cannot move the robot until the user enables it.
- Do not paste real-robot launch/enable commands into new files. They live in `src/project_information.txt`.
- Search files with the Read/Grep tools, not shell.

---

## 1. The project in one paragraph

A robot grips one end of a straight-at-rest Nitinol **rod** and steers its **tip** to a target pose that is
unreachable without deforming the rod against an **edge of a static polyhedral obstacle** (a vertical
**pole**). While the rod touches the edge at a single point (the *edge-contact mode*), the contact point acts
as an *ad-hoc joint*. During execution the tip is not observed: tip and contact state are estimated from
gripper pose + wrist F/T. A **camera and a motion capture system** provide ground truth, privileged
information and rewards **during training only**; at test time they only score outcomes.

Paper (draft title *Haptic-Based Contact-Aided Elastic Rod Manipulation*): RSS 2027. Stage 1 extended
abstract was due 2026-12-04; Stage 2 final paper (if invited) due 2027-04-16. `main.tex` is currently in
`submission` (double-blind) mode, so **nothing identifying the group (names, lab, logos, links) may reach
figures, photos or text.**

Components (the pipeline this code must support):
1. **Motion primitives** that keep the rod in the edge-contact mode.
2. **State estimator `f`**: wrist wrench + gravity direction -> contact point, contact arc length, tip pose.
3. **RL steering policy** over the primitives (teacher-student: SAC teacher with privileged state, DAgger student).
4. **Baselines/ablations**: inverse-Jacobian controller with a learned deformation model; RL policies with fewer inputs.

**Hypotheses** (Stav's, as currently written in the paper; do not reword or add any, and do not put
hypothesis claims in code or docs):
- **H1**: in the edge-contact mode, proprioception and F/T readings suffice to estimate the tip pose and the
  contact point. Supported if, on held-out data and for at least one model, mean tip position and direction
  errors are within `eps_p`, `eps_theta` and mean contact-point errors (`||p~ - p||`, `|l~ - l|`) are within `eps_p`.
- **H2**: for targets in `T_ec \ T_free`, an RL policy over the primitives has a higher success rate and a
  lower mean duration `T = sum tau_k` than an inverse-Jacobian controller with a learned deformation model
  using the same estimator.
- Tolerances in the experiment: `eps_p = 1 cm`, `eps_theta = 5 deg`.

**No data exists yet.**

---

## 2. Hardware stack

### 2.1 Robot: Yaskawa Motoman SDA10F (controller FS100, 192.168.255.3)
- Dual-arm with a torso; the paper uses **one 7-DOF arm** ("a 7-DOF robot arm with a wrist F/T sensor grasps the rod").
- ROS 1 Noetic + MoveIt; `src/motoman` (submodule), `motoman_sda10f_moveit_config`, `motoman_sda10f_support`.
- Frames in the workspace: `base_link`, `arm_left_link_tool0`, `arm_right_link_tool0`. MoveIt logs that the
  groups `torso`, `arms`, `sda10f` are not chains (KDL IK only works for single arms). **Check the SRDF for
  the real per-arm group names before coding.**
- **The LEFT arm holds the rod** (confirmed by Stav, 2026-12-14): tool frame `arm_left_link_tool0`, joints
  `arm_left_joint_1_s ... arm_left_joint_7_t`. The right arm is not used for the rod (the camera may sit on it).
  URDF facts (read from `motoman_sda10f_support`): the torso base sits 1.2 m above `base_link`; each arm is
  7 revolute joints; `link_tool0` is the 7th link rotated 180 deg about z.
- Gripper: "parallel gripper", model still a TODO in the paper. `src/robotiq` exists (blacklisted in the
  build with ZED). **Confirm the gripper and how the rod is clamped.** The gripper's weight must be
  compensated in the F/T reading.
- Speed is limited on the pendant (management mode); errors are cleared on the pendant with CANCEL.
- `src/yaron_plan_to_gaol` holds our collision-wall script and a random-motion test that **moves the robot**.
  Never run it. I have not read it; read it for planning-scene conventions.
- Real-robot launch/enable commands: `src/project_information.txt` (user runs them).

### 2.2 F/T sensor: Bota SenseONE (EtherCAT), model `BFT-SENS-ECAT-M8`
- Mounted at the **wrist**, so the wrench includes the gripper's weight; the estimator needs the
  **gravity-compensated wrench** (needs a gripper mass/center-of-mass calibration; not done as far as notes show).
- Plugged **directly** into PC port `enp2s0`, never into the switch (EtherCAT uses raw frames). The robot
  is on `eno1` via the switch.
- Driver: `ros-noetic-bota-driver` plus our wrapper `src/bota_ft_sensor` (`bota.launch`; the wrapper overrides
  the vendor launch file's hard-coded bus/product name). Needs `rtprio` limits (vendor docs; unknown if set).
- Topic `/bus0/ft_sensor0/ft_sensor_readings/wrench` (`geometry_msgs/WrenchStamped`).
  Tare: service `/bus0/ft_sensor0/reset_wrench` (command in `project_information.txt`).
  Check detection with `slaveinfo enp2s0` (cannot ping it).
- The method needs tare handling with the rod **out of contact**. The paper text (draft) mentions taring
  before each trial; an earlier draft said every `N_tare` samples. Make the interval a parameter.
- Unknown yet: publish rate, frame id, sign convention, drift, noise. Measure and document first.

### 2.3 Camera: Intel RealSense D435 (labels and rewards during training only)
- Must be on a **USB 3** link (`lsusb -t` must show 5000M). udev rule in `env/udev/99-realsense.rules`.
- Launch `rs_camera.launch`; topics `/camera/color/image_raw`, `/camera/color/camera_info`,
  `/camera/depth/image_rect_raw`. **Use the color image, not depth** (the paper: depth cameras are unreliable
  for thin rods). Fix the exposure (`rqt_reconfigure`).
- Its job in the paper: the **contact point** and **arc length** labels, see 3.1.
- Camera pose in the robot frame, two prepared options (`src/hand_eye_calibration`, data in `calib_data/`):
  1. eye-to-hand ChArUco calibration publishing `base_link -> camera_calib_optical_frame`, "a few mm". Board
     numbers in `config/charuco.yaml` were placeholders when I read them; verify they were measured.
  2. manual mount on the right arm: `calib_data/manual_mount.yaml`, `parent: arm_right_link_tool0`,
     `child: camera_link`, xyz (0.008, -0.009, 0.085) m, yaw -90 deg; cm-level.
  Which is used for experiments is undecided. If the camera rides on an arm, its labels are only valid at the
  pose it was calibrated in.
- ZED 2 / ZED Mini are **unusable** (GPU too old). `aruco_zed_detector` still reads ZED topics, and needs
  OpenCV >= 4.7: not adapted to the D435.

### 2.4 Motion capture system (new in the current paper; nothing in the workspace yet)
- Measures the **tip pose** (`p_tip`, `t_tip`) in the robot frame by tracking a **small marker cluster at the
  tip**, which also stands in for a tip-mounted tool.
- Model, ROS driver, frame, rate, and the **mocap-to-robot-base calibration** are all unknown. This is the
  first thing to establish before ground-truth code. The tip-marker cluster must give the tip point, so the
  fixed offset from the cluster to the rod tip is needed.
- The contact point comes from the camera and the tip from mocap, so both must be in the same robot frame;
  the consistency of the two calibrations bounds the label quality.

### 2.5 Compute and software environment
- Host Ubuntu 24.04; **everything ROS runs in the distrobox container `noetic`** (Ubuntu 20.04, Python 3.8).
  `distrobox enter noetic`; build `cd ~/catkin_ws && catkin build`; new box terminal after each build.
- Container Python is 3.8; keep ROS packages Noetic-compatible. Training can run outside ROS on the logged data.
- No useful GPU (GT 730). The estimator is a small fully-connected net; RL is on the real robot.
- Git: code repo is `~/catkin_ws/src`; environment repo is `~/catkin_ws/env`. Commit only if the user asks.

### 2.6 Network
| Link | Port | Address |
|---|---|---|
| Robot controller (FS100) | `eno1` via switch | 192.168.255.3; PC also has 192.168.255.100/24 on `eno1` |
| Bota sensor | `enp2s0`, direct cable | no IP |
| RealSense | USB 3 | |

### 2.7 Planning model and environment (built 2026-12-14, confirmed by Stav)
Packages (all new; the stock `motoman` submodule is untouched):
- `dlo_description`: `urdf/sda10f_rod.xacro` (stock SDA10F + tool stack on the LEFT arm; args `with_rod`,
  `ft_yaw_deg`), `urdf/rod_tool.xacro`, `meshes/chuck_cone.stl` (made by `scripts/make_chuck_mesh.py`),
  `config/environment.yaml`, `scripts/add_environment.py`, `launch/environment.launch`, `scripts/check_models.sh`.
- `dlo_moveit_config`: SRDF variant (stock SRDF + extra disabled pairs for the tool stack), `planning_context.launch`,
  `move_group.launch`, `demo.launch` (simulation, fake controllers) and `moveit_planning_execution.launch` (real
  robot; user runs). MoveIt config of the robot itself: `src/motoman/moveit/motoman_sda10f_moveit_config`
  (SRDF `config/motoman_sda10f.srdf`, group `arm_left` is a joint list, KDL IK).
- Not yet written: `dlo_msgs`, `edge_contact_primitives` (executor). Decided later: service + a stop service +
  status topic, Python, no force sensor in simulation (`use_ft` flag), very slow motion (placeholders), no
  segmented execution for now.

Tool stack along +z of `arm_left_link_tool0` (rod points along +z): flange 0-0.05 (diameter 0.08), Bota 0.05-0.08
(diameter 0.08), chuck cone 0.08-0.18 (base diameter 0.08, narrowing to the rod), rod 0.18-0.83 (diameter 2.5 mm,
**L = 0.65 m**). Frames: `rod_base_link` = D(0) (18 cm from tool0), `rod_tip_link` = tip of the STRAIGHT rod,
`ft_sensor_frame` = sensor centre rotated about z by `ft_yaw_deg` = **-135 deg** relative to tool0 (measured by Stav,
2026-12-14; the earlier -45 and 135 were sign mix-ups).
The rod is a rigid straight collision object; collisions rod <-> pole are allowed at run time, the rest is checked.

Environment (frame `base_link`, +x forward to the table, +y left, +z up):
- Table: solid box, near 110 cm edge at x = 0.33, depth 1.50 (x), width 1.10 (y, centered), height 0.76,
  **top at z = 0.57**. Floor: top at z = -0.19 (table bottom).
- Pole: radius 0.0075, height 0.51, axis at x = 0.33 + 0.68 = 1.01, y = 0 (assumed), z from 0.57 to 1.08.
  The edge `e` is the **axis** (the rod touches the surface about 0.875 cm off the axis; ignored for now).
  `add_environment.py` publishes TF `base_link -> pole_edge` (origin = base of the axis, z along the edge) and the
  private params `/dlo_environment/pole_edge` (u, v, d, length, radius).
- Virtual safety walls stay in `yaron_plan_to_gaol/scripts/add_walls.py` (separate script, run separately).
- Board and screen: not built yet; to be added to `environment.yaml` later.

---

## 3. Experimental setup (`5_experiments.tex`)

- A **thin vertical pole**; its axis is the contact edge `e`. A **board with a grid of numbered square cells**
  stands "around a corner from the robot", and a **screen** between the robot and the board, so that every
  target needs contact with the pole. The robot presses the rod around the screen against the pole and
  **stabs** a cell: tip within a small distance of the cell center, from different directions.
  Figures: `figures/board_screen.pdf` (experiment), `figures/yaron_demo.png` (teaser), `figures/notation.pdf`,
  `figures/primitives.pdf`, `figures/edge_contact_cases.pdf`. Open them with Read.
- Camera and mocap view the scene. Grid size, board/pole/screen positions, pole cross-section, rod length and
  diameter are **not specified** in the text.
- **Targets and starts**: 100 start-target pairs, formed before training by pairing each of **50 targets**
  with start states drawn at random from a set of **30**.
  - Target `T* = (p_tip*, t_tip*)`: sample a cell uniformly; `p_tip*` = cell center on the board surface;
    `t_tip*` uniform within a **30 deg cone** about the board normal pointing into the board.
  - All targets must lie in `T_ec \ T_free` (by the placement of board, pole and screen).
  - Start state: a **low-force state** of the edge-contact mode (rod nearly straight). Sample `m`, `l` and
    `D'(l)` uniformly; place the gripper at `p - l D'(l)` with its z-axis along `D'(l)`, add a default roll,
    solve IK, **redraw samples with no collision-free solution**.
- **Testing H1**: several neural models on held-out data of the estimation dataset, from models using only
  the current measurement to models that also use **past actions and states**. Mean error for each of
  `p`, `l`, `p_tip`, `t_tip`.
- **Testing H2**: four controllers on the same 100 pairs, **5 runs per pair**:
  1. full RL policy: proprioception, raw F/T, and the explicit estimates from `f`;
  2. RL policy with proprioception and the F/T reading but **no explicit estimates** (the text calls this
     "proprioception and `f`", reusing the symbol `f`; it most likely means the raw F/T reading, confirm);
  3. RL policy with proprioception only;
  4. inverse-Jacobian baseline.
  A trial succeeds once `p_err <= 1 cm` and `t_err <= 5 deg` (mocap measures the tip after every step); it
  fails on lost contact, collision, force above `f_max`, or if there is no success within a time limit or a
  maximum number of primitives. Report success rate and, over successes, time to success, `p_err`, `t_err`.
  (A commented-out line also tares the F/T sensor before each trial and randomizes trial order.)

### 3.1 Ground truth (from `4_method.tex`, data paragraph)
- **Tip pose**: motion capture, marker cluster at the tip.
- **Contact point `p`**: color camera. Fiducial markers on the obstacle locate the edge `e` in 3D; `p` is the
  point where the camera ray through the imaged crossing of rod and edge meets `e`.
- **Arc length `l`**: **colored bands at known arc lengths** on the rod, interpolated between the two bands
  adjacent to `p`.
- Discard samples in which the camera shows lost contact. Split by primitive sequence.
- Not in the current text but advisable (it was in an earlier draft): measure the label error by placing
  the marked rod at known poses before collecting; it bounds what `H1` can resolve.

---

## 4. Method as drafted (what the code must support)

### 4.1 Notation (`3_preliminaries.tex`)
- Rod `D(s)`, `s in [0,L]`, inextensible isotropic Kirchhoff rod, straight at rest; `D(0)` held by gripper `g`,
  tip `D(L)`. All poses in the robot base frame unless stated.
- Gripper pose `g in SE(3)`; tip pose `(p_tip, t_tip) in R^3 x S^2` (roll ignored).
- Observation at step `k`: `o_k = (g_k, w_k)`, `w = (f, tau) in R^6` wrist wrench; gripper pose from encoders.
- Edge `e: [0,l_e] -> R^3`, unit direction `d`. **Edge-contact mode**: the only contact is one point
  `p = e(m) = D(l)` on the edge, pressed with positive force. Tangent `D'(l)`, normal `n = d x D'(l)`.
- Free segment is straight: `p_tip = p + D'(l)(L - l)`, `t_tip = D'(l)`. Analysis neglects gravity and friction;
  the real system has both, hence a learned estimator.
- `T_free` / `T_ec`: tip poses reachable without contact / in the edge-contact mode.
- **Problem**: given the edge pose and length, a start state in the mode, a target in `T_ec \ T_free` reachable
  without leaving the mode, and `eps_p`, `eps_theta`: find gripper motions, using only `o_k`, that bring the
  tip within tolerance while staying in the mode and avoiding collisions.

### 4.2 Motion primitives (the main deliverable of the coding effort)
A primitive `a = (c, theta)` is a quasi-static gripper motion, executed as a slow Cartesian gripper path.

| Type | Parameter | Motion | Changes |
|---|---|---|---|
| Slide | `theta in R` | translate gripper by `theta` along `d` | rod moves rigidly along the edge; only `m` |
| Advance / Retract | `theta > 0` | translate gripper forward / backward along `D'(l)` | tip moves along `t_tip`; only `l` |
| Rotate | `theta in R` | turn gripper by `theta` about the axis through `p` along `n` | rod turns rigidly about `p`; only the angle between `D'(l)` and `d` |
| Apex shift | `theta in R^2` | translate gripper, no rotation, in the plane through `p` spanned by `D'(l)` and `n` | moves the apex of the bent grasped segment; changes `D'(l)` and the tip pose |

- Slide, advance and retract are defined only in a **low-force state** (`||f|| < f_low`, rod nearly straight);
  the policy may select them only there.
- Execution stops when `||f|| < f_min` (lost contact) or `||f|| > f_max` (safety of people and equipment).
  Failure also on collision. `f_low`, `f_min`, `f_max`, `theta` bounds are **not set**.
- The scope note in `writing_context.md` lists the families as slide, advance/retract, and "a few rotations
  about different axes"; the paper realizes them as rotate + apex shift. Keep the primitive set **pluggable**
  (common interface + registry), do not hard-code five.
- Each primitive needs the geometry from the current contact state `(m, l, D'(l))` and the edge pose. During data
  collection and teacher training the contact state comes from labels; at deployment from `f`.

### 4.3 Estimation data collection (offline, real robot)
- Start from **random states in the edge-contact mode**; execute **random primitives with random parameters**.
  After each primitive: stop, **wait until the rod is at rest**, record a sample.
- Sample = `o_k` **averaged over a short window**, plus ground truth `(tip_k, p_k, l_k)` (see 3.1).
- Data collected with a **single obstacle placement**; the estimator is expected to generalize to other
  placements if the edge has a similar orientation relative to gravity.
- Split by **primitive sequence** (held-out samples from unseen sequences) => log sequence/episode id and step index.
- Some H1 models use **past actions and states** => log the full history (action `(c, theta)`, state before,
  state after, outcome, `tau_k`), not isolated samples.
- Consecutive samples are transitions under random primitives and **seed the RL replay buffer**.
- Baseline data: a separate offline set of **small random gripper displacements `delta g`** (6-D) in the mode:
  `(o_k, tip_k, delta g, tip_{k+1})`, to learn `J_psi(o_k)` by minimizing `||Delta tip - J_psi delta g||^2`.
- Log **raw** values (wrench, gripper pose, mocap, camera detections, calibration versions, thresholds), so
  features can be recomputed offline.

### 4.4 Estimator `f`
- Defined **in the gripper frame**. Input, **9 numbers**: wrench `w_k` compensated for the gripper's weight (6)
  + the direction of gravity (3) in the gripper frame. The gripper pose and the edge pose are not inputs.
- Output: contact point `p~` (3), arc length `l~`, tip position (3), unnormalized tip direction `t^` (3),
  with `t~ = t^/||t^||`. Estimates are transformed to the robot frame with `g_k` to compare with ground truth.
- Fully-connected network (size not fixed in the text). Loss: squared error on `p~`, `l~`, `p_tip~` plus
  `lambda (1 - t~ . t_tip)`.

### 4.5 Steering policy and baseline
- Reward `R_k = -tau_k - R_f 1_f(k)`; failure = lost contact, force above `f_max`, collision, or exceeding
  `K` primitives. `R_f` larger than any episode duration. **No tip-error term** in the reward.
  Episode succeeds when both errors are within tolerance.
- Teacher `pi_T(a | s_k, T*)` with privileged `s_k = (o_k, p, l, tip)` from camera + mocap; a task policy
  (primitive type) plus per-type parameter policies; trained with **SAC**; **hindsight relabeling**; replay
  buffer seeded with the estimation data; targets drawn from tip poses reached by `N` random primitives, with
  `N` increased as a curriculum.
- Student `pi_S`: same architecture, input uses estimates of `f`; initialized from the teacher; **DAgger**.
  End-to-end student `pi_S'`: receives `o_k` directly; only layers beyond the input are initialized from the teacher.
- Baseline: global Jacobian `J_psi(o_k)` learned offline; `delta g_k = eta J_psi^+ e_k` (`e_k` = target minus
  estimate); same observations, estimator and stopping rules as the policies.
- Policies are trained **on the real robot** (no usable simulator for forceful rod contact). That needs a
  **scripted reset** to random edge-contact start states (the previous draft said "uses the camera"; it is not
  in the current text but real-robot RL needs it), logging of every episode, and hands-off-safe operation.

---

## 5. Suggested package breakdown (proposal; confirm with Stav)

ROS 1 Noetic, Python 3.8, catkin, new packages in `~/catkin_ws/src`.
1. **`edge_contact_primitives`**: geometry library with no ROS (edge frame, `n`, `d`, path generators for each
   primitive given edge, contact state, gripper pose, `theta`); unit tests; then a thin ROS wrapper with
   `dry_run`, speed/force limits, stop rules, rest detection.
2. **`ft_utils`**: wrench windowing, gravity-compensation calibration and application, gravity direction in
   the gripper frame, tare helper, time sync with joint states.
3. **`rod_ground_truth`**: mocap bridge (tip pose in `base_link`), color-image detection of pole fiducials,
   rod bands and the rod/edge crossing -> `p`, `l`; label-accuracy check tool.
4. **`dlo_data_collection`**: loop reset/start state -> random primitive -> execute -> wait for rest -> record;
   periodic tare; resume-safe; metadata per dataset (calibrations, thresholds, git hash). Includes the
   start-state sampler (m, l, tangent, IK with collision check) and the separate `delta g` baseline set.
5. **`dlo_learning`** (mostly non-ROS): dataset loader with split-by-sequence and history windows, estimator
   models, Jacobian baseline, SAC / HER / DAgger, evaluation scripts.
6. **`dlo_experiment`**: target sampler (cell + 30 deg cone), the 100-pair schedule x 5 runs x 4 controllers,
   success/failure logic with mocap, per-trial tare.
Sensible order: (1) and (2) first, in a form the user can test with the robot moved by hand -> (3) -> (4) with
`dry_run` -> (5) -> reset + RL -> (6).

---

## 6. Conventions

- Paper terms in code names: *rod* (Nitinol; never call the pole "rod"), *pole*, *edge*, *tip*, *contact point*,
  *gripper pose*, *wrench* (F/T), *motion primitive*, *low-force state*. "Haptic" = umbrella for F/T + tactile.
- Poses in `base_link` unless named `..._in_gripper` or similar. SI units (m, rad, N, Nm, s).
- Log raw data; version calibrations and thresholds in each dataset.
- Explicit time synchronization between F/T, joint states, camera and mocap.
- No identifying names, lab names or URLs in anything that can reach the paper.

---

## 7. Open questions (ask Stav; do not guess)

1. Motion capture: system, ROS driver, rate, marker-cluster geometry, calibration to `base_link`.
2. Is the camera fixed or on the right arm; which camera-pose calibration is used. (Rod arm = left, answered.)
3. Gripper model, rod clamping, rod length/diameter/count; F/T rate, frame, sign, gripper-weight calibration.
4. Pole cross-section, edge pose measurement, fiducial placement; board grid size, board and screen geometry.
5. Final primitive set and ranges of `theta`; `f_low`, `f_min`, `f_max`, `K`, time limit, tare interval, `N` curriculum.
6. Meaning of the 30 start states (fixed set drawn once?) and of "random state" starts during data collection.
7. Is ablation 2 "proprioception + raw F/T" (text says "proprioception and `f`")?
8. Do tactile sensors enter the plan (`writing_context.md` mentions them)? Nothing is installed.
9. Slow Cartesian paths: MoveIt Cartesian paths or a streaming interface? (Either way, user-run only.)
10. Stage 1 status and dataset size/time budget on the real robot.

---

## 8. Where things live

| What | Path |
|---|---|
| Paper | `src/paper_rss2027/` (`main.tex`, `sections/`, `figures/`, `writing_context.md`, `CLAUDE.md`) |
| Old notes (mostly obsolete: ring, two grippers) | `src/paper_rss2027/material/` |
| Operations cheat sheet and real-robot commands | `src/project_information.txt`, `src/README.md` |
| Hand-eye calibration | `src/hand_eye_calibration/`, data in `calib_data/` |
| Bota wrapper | `src/bota_ft_sensor/` |
| Walls / planning demos (moves the robot; read only) | `src/yaron_plan_to_gaol/` |
| Container and build recipe | `env/` |
| Safety layers | `env/safety/SAFETY.md`, `env/safety/robot_allowlist.txt` |
