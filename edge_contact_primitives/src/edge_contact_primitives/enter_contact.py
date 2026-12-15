"""Enter edge contact: move the rod in a straight line towards the pole's edge until the F/T sensor reports contact.

THIS CODE CAN MOVE THE ROBOT (only with execute=True). It is written to be run by the user, never by Claude.

What it does
  1. Reads the rod (TF: rod_base_link -> rod_tip_link) and the pole axis (parameter /dlo_environment/pole_edge) and
     computes the shortest distance between the rod segment and the pole's centre line: the closest points, the
     direction n of the common perpendicular, and the contact state (ell = arc length along the rod from D(0),
     m = height of the contact along the edge).
  2. Plans a straight Cartesian path of the end effector (pure translation along n, orientation unchanged) that ends
     `search_margin` beyond the nominal contact position, with a very slow trapezoidal time profile.
  3. dry run (execute=False, the default): stops here, after publishing RViz markers. Nothing is sent to the robot.
  4. execute=True: takes an F/T baseline (the robot is still), starts the motion asynchronously and watches the F/T
     sensor on every sample. Contact = force rise along the expected direction (the contact force is opposite to the
     motion, expressed in the sensor frame) above f_contact for `debounce` seconds. On contact (or on any anomaly) the
     motion is stopped. With use_ft=False (simulation) it moves to the nominal contact position and stops there.
"""
import copy
import inspect
import math
import time

import moveit_commander
import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import Point
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import (GetPositionIK, GetPositionIKRequest, GetStateValidity, GetStateValidityRequest)
from visualization_msgs.msg import Marker, MarkerArray

from .ft_monitor import ContactDetector, FTMonitor
from .geometry import closest_points_segments, quat_to_matrix, trapezoid_times

# All lengths in meters, forces in newtons. The motion and force values are conservative PLACEHOLDERS.
DEFAULTS = {
    "group": "arm_left",
    "ee_link": "arm_left_link_tool0",        # link whose pose is translated (any link rigidly attached to the arm)
    "base_frame": "base_link",
    "rod_base_frame": "rod_base_link",       # D(0), where the rod leaves the chuck
    "rod_tip_frame": "rod_tip_link",
    "rod_radius": 0.00125,
    "pole_param": "/dlo_environment/pole_edge",   # set by dlo_description/scripts/add_environment.py
    "ft_frame": "ft_sensor_frame",
    "ft_topic": "/bus0/ft_sensor0/ft_sensor_readings/wrench",
    "use_ft": True,                          # False: no F/T (simulation), stop at the nominal contact position
    "ft_sign": 1,                            # +1: a contact force reads OPPOSITE to the motion; -1: along the motion
    "execute": False,                        # False = dry run: plan and report only, nothing is sent to the robot
    "marker_hold": 60.0,                     # s the node stays alive after a dry run so RViz can show the markers
    # motion
    "speed": 0.005,                          # m/s
    "max_speed": 0.02,                       # hard cap on `speed`
    "accel": 0.005,                          # m/s^2, ramp up/down (1 s to reach 5 mm/s)
    "eef_step": 0.002,                       # m, spacing of the Cartesian waypoints
    "max_joint_step": 0.05,                  # rad, largest joint change between waypoints (detects IK branch jumps)
    "search_margin": 0.05,                 # m, how far past the nominal contact position the path continues
    "max_travel": 0.30,                      # m, longest path accepted (bring the rod closer by hand otherwise)
    # which part of the rod / edge may be used for the contact
    "min_ell": 0.05,                         # m from the chuck
    "min_tip_distance": 0.05,                # m from the rod tip
    "pole_end_margin": 0.03,                 # m from either end of the pole
    # contact detection
    "f_contact": 0.15,                        # N, force rise along the expected direction
    "f_abort": 3.0,                          # N, force rise in any direction: stop and abort
    "debounce": 0.02,                        # s the contact condition must hold
    "baseline_time": 1.0,                    # s of F/T recording before the motion
    "baseline_max_std": 0.1,                 # N, largest allowed noise of the baseline
    "ft_timeout": 0.1,                       # s without F/T samples during the motion -> stop
}


class ApproachError(Exception):
    """The requested approach is not possible or not safe; nothing was moved."""


class Config(object):
    def __init__(self, **kw):
        for k, v in DEFAULTS.items():
            setattr(self, k, kw.get(k, v))
        for k in ("rod_radius", "speed", "max_speed", "accel", "eef_step", "max_joint_step", "search_margin",
                  "max_travel", "marker_hold", "min_ell", "min_tip_distance", "pole_end_margin", "f_contact",
                  "f_abort", "debounce", "baseline_time", "baseline_max_std", "ft_timeout"):
            setattr(self, k, float(getattr(self, k)))
        self.ft_sign = 1.0 if float(self.ft_sign) >= 0 else -1.0

    @classmethod
    def from_params(cls):
        return cls(**{k: rospy.get_param("~" + k, v) for k, v in DEFAULTS.items()})


class EnterEdgeContact(object):
    def __init__(self, cfg, group=None):
        self.cfg = cfg
        if cfg.speed > cfg.max_speed:
            rospy.logwarn("speed %.4f m/s exceeds max_speed, using %.4f", cfg.speed, cfg.max_speed)
            cfg.speed = cfg.max_speed
        if cfg.speed <= 0 or cfg.accel <= 0:
            raise ValueError("speed and accel must be positive")
        self.group = group or moveit_commander.MoveGroupCommander(cfg.group)
        if self.group.set_end_effector_link(cfg.ee_link) is False:
            raise ApproachError("MoveIt does not know the link %s" % cfg.ee_link)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.marker_pub = rospy.Publisher("~markers", MarkerArray, queue_size=1, latch=True)
        self.ft = None
        self._markers = None
        self._moving = False
        rospy.on_shutdown(self._stop_if_moving)

    # ---- helpers ------------------------------------------------------------------------------------------------
    def _tf(self, target, source, timeout=5.0):
        """(translation, rotation matrix) of frame `source` expressed in frame `target`."""
        try:
            tr = self.tf_buffer.lookup_transform(target, source, rospy.Time(0), rospy.Duration(timeout))
        except tf2_ros.TransformException as exc:
            raise ApproachError("TF %s <- %s not available: %s" % (target, source, exc))
        t, q = tr.transform.translation, tr.transform.rotation
        return np.array([t.x, t.y, t.z]), quat_to_matrix([q.x, q.y, q.z, q.w])

    def _pole(self):
        pole = rospy.get_param(self.cfg.pole_param, None)
        if not pole:
            raise ApproachError("parameter %s not set: start the environment node (dlo_description environment.launch)"
                                % self.cfg.pole_param)
        if pole["frame"].lstrip("/") != self.cfg.base_frame:
            raise ApproachError("the pole is given in frame %s, expected %s" % (pole["frame"], self.cfg.base_frame))
        return np.array(pole["u"], float), np.array(pole["v"], float), float(pole["radius"])

    def _stop_if_moving(self):
        if self._moving:
            self._moving = False
            self.group.stop()

    # ---- 1. geometry ----------------------------------------------------------------------------------------------
    def compute_approach(self):
        """Shortest distance between the rod and the pole's centre line, and the straight approach it defines."""
        c = self.cfg
        rod_base, _ = self._tf(c.base_frame, c.rod_base_frame)
        rod_tip, _ = self._tf(c.base_frame, c.rod_tip_frame)
        u, v, r_pole = self._pole()

        L = float(np.linalg.norm(rod_tip - rod_base))
        pole_len = float(np.linalg.norm(v - u))
        rod_dir = (rod_tip - rod_base) / L
        pole_dir = (v - u) / pole_len
        if np.linalg.norm(np.cross(rod_dir, pole_dir)) < 0.05:
            raise ApproachError("the rod is (nearly) parallel to the pole: no unique closest point. "
                                "Re-orient the rod first (e.g. go to the 'home' configuration).")

        c_rod, c_pole, s, t = closest_points_segments(rod_base, rod_tip, u, v)
        ell, m = s * L, t * pole_len
        if ell < c.min_ell or ell > L - c.min_tip_distance:
            raise ApproachError("the closest rod point is at ell = %.3f m of %.3f m (allowed %.3f .. %.3f): the pole "
                                "is not beside the usable part of the rod" % (ell, L, c.min_ell, L - c.min_tip_distance))
        if m < c.pole_end_margin or m > pole_len - c.pole_end_margin:
            raise ApproachError("the closest point on the pole is at height m = %.3f m of %.3f m (allowed %.3f .. %.3f):"
                                " the rod is above or below the pole" % (m, pole_len, c.pole_end_margin,
                                                                         pole_len - c.pole_end_margin))
        gap = c_pole - c_rod
        d = float(np.linalg.norm(gap))
        d_contact = d - (r_pole + c.rod_radius)
        if d_contact <= 0.001:
            raise ApproachError("the rod is already at/inside the contact distance (%.1f mm to touching)"
                                % (d_contact * 1000.0))
        n = gap / d
        if abs(n[2]) > 0.3:
            rospy.logwarn("the approach direction is not horizontal: n = %s", np.round(n, 3))
        path_len = d_contact + (c.search_margin if c.use_ft else 0.0)
        if path_len > c.max_travel:
            raise ApproachError("the straight path would be %.3f m, longer than max_travel = %.3f m: move the rod "
                                "closer to the pole first" % (path_len, c.max_travel))
        return {"rod_base": rod_base, "rod_tip": rod_tip, "rod_length": L, "c_rod": c_rod, "c_pole": c_pole,
                "ell": ell, "m": m, "distance": d, "d_contact": d_contact, "n": n, "path_len": path_len,
                "pole_radius": r_pole}

    def _publish_markers(self, ap):
        c = self.cfg
        arr = MarkerArray()

        def marker(mid, mtype, color, scale):
            mk = Marker()
            mk.header.frame_id = c.base_frame
            mk.header.stamp = rospy.Time.now()
            mk.ns = "enter_edge_contact"
            mk.id = mid
            mk.type = mtype
            mk.action = Marker.ADD
            mk.pose.orientation.w = 1.0
            mk.scale.x, mk.scale.y, mk.scale.z = scale
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = color
            return mk

        def pt(p):
            return Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))

        line = marker(0, Marker.LINE_LIST, (1.0, 0.8, 0.0, 1.0), (0.003, 0, 0))   # shortest distance rod <-> axis
        line.points = [pt(ap["c_rod"]), pt(ap["c_pole"])]
        path = marker(1, Marker.LINE_LIST, (0.0, 0.8, 0.2, 1.0), (0.004, 0, 0))   # path of the closest rod point
        path.points = [pt(ap["c_rod"]), pt(ap["c_rod"] + ap["n"] * ap["path_len"])]
        for mid, p, color in ((2, ap["c_rod"], (1.0, 0.3, 0.0, 1.0)), (3, ap["c_pole"], (0.0, 0.5, 1.0, 1.0))):
            sp = marker(mid, Marker.SPHERE, color, (0.015, 0.015, 0.015))
            sp.pose.position = pt(p)
            arr.markers.append(sp)
        arr.markers += [line, path]
        self._markers = arr
        self.marker_pub.publish(arr)

    def hold_markers(self, seconds):
        """Keep the node (and so the latched markers) alive for `seconds` so that RViz can show them."""
        if self._markers is None or seconds <= 0:
            return
        rospy.loginfo("Markers stay on /enter_edge_contact/markers for %.0f s (RViz: Add -> MarkerArray, fixed frame %s). "
                      "Ctrl-C to exit.", seconds, self.cfg.base_frame)
        t_end = time.time() + seconds
        while not rospy.is_shutdown() and time.time() < t_end:
            self.marker_pub.publish(self._markers)
            rospy.sleep(1.0)

    # ---- 2. path --------------------------------------------------------------------------------------------------
    def plan_path(self, ap):
        """Straight Cartesian path (pure translation along n) with a slow trapezoidal time profile.
        Returns (plan, duration). Raises ApproachError if the path is not fully collision-free / continuous."""
        c, group = self.cfg, self.group
        frame = group.get_planning_frame().lstrip("/")
        if frame not in (c.base_frame, "world"):   # world -> base_link is the identity (fixed virtual joint)
            raise ApproachError("planning frame is '%s'; expected %s or world" % (frame, c.base_frame))

        start = group.get_current_pose(c.ee_link).pose
        goal = self._shifted(start, ap["n"], ap["path_len"])
        q_now = np.array(group.get_current_joint_values())

        plan, fraction = self._cartesian(goal, True)
        pts = plan.joint_trajectory.points
        if fraction < 0.999 or len(pts) < 2:
            try:
                why = self._diagnose(start, ap)
            except Exception as exc:   # the diagnosis must never hide the real error
                why = "(diagnosis failed: %s)" % exc
            raise ApproachError("the straight path is only %.1f%% feasible.\n%s" % (100.0 * fraction, why))
        if list(plan.joint_trajectory.joint_names) != list(group.get_active_joints()):
            raise ApproachError("unexpected joint order in the planned trajectory")
        Q = np.array([p.positions for p in pts])
        if np.max(np.abs(Q[0] - q_now)) > 0.02:
            raise ApproachError("the planned path does not start at the current joint state")
        step = float(np.max(np.abs(np.diff(Q, axis=0))))
        if step > c.max_joint_step:
            raise ApproachError("a joint moves %.3f rad between two waypoints (> %.3f): the IK solution jumps "
                                "(redundancy/singularity). Try another starting pose." % (step, c.max_joint_step))

        # the waypoints are evenly spaced along the line: time-parameterize them by arc length
        s = np.linspace(0.0, ap["path_len"], len(pts))
        times, duration = trapezoid_times(s, ap["path_len"], c.speed, c.accel)
        for k, p in enumerate(pts):
            p.time_from_start = rospy.Duration.from_sec(times[k])
            if k == 0 or k == len(pts) - 1:
                p.velocities = [0.0] * Q.shape[1]
            else:
                p.velocities = list((Q[k + 1] - Q[k - 1]) / (times[k + 1] - times[k - 1]))
            p.accelerations = []
        return plan, duration

    def _cartesian(self, goal, avoid_collisions):
        """MoveIt straight-line path from the current state to the pose `goal`. Returns (plan, fraction).
        The signature differs between MoveIt versions: (waypoints, eef_step, jump_threshold, avoid_collisions) in
        older ones, (waypoints, eef_step, avoid_collisions) in newer ones. Joint jumps are checked separately."""
        f = self.group.compute_cartesian_path
        if "jump_threshold" in inspect.signature(f).parameters:
            return f([goal], self.cfg.eef_step, 0.0, avoid_collisions=avoid_collisions)
        return f([goal], self.cfg.eef_step, avoid_collisions=avoid_collisions)

    def _diagnose(self, start, ap):
        """Explain a failed Cartesian path (queries only, nothing moves): collision or IK?"""
        c = self.cfg
        names = {v: k for k, v in vars(MoveItErrorCodes).items() if k.isupper() and isinstance(v, int)}
        out = []
        goal = self._shifted(start, ap["n"], ap["path_len"])
        _, frac = self._cartesian(goal, False)
        out.append("  without collision checking the path is %.1f%% feasible" % (100.0 * frac))

        rospy.wait_for_service("/check_state_validity", 2.0)
        req = GetStateValidityRequest()
        req.group_name = c.group
        req.robot_state = moveit_commander.RobotCommander().get_current_state()
        res = rospy.ServiceProxy("/check_state_validity", GetStateValidity)(req)
        if res.valid:
            out.append("  the current state is valid (no collision)")
        else:
            pairs = sorted(set("%s <-> %s" % (k.contact_body_1, k.contact_body_2) for k in res.contacts))
            out.append("  the CURRENT state is in collision / invalid: %s" % (", ".join(pairs) or "see move_group log"))

        rospy.wait_for_service("/compute_ik", 2.0)
        ik = rospy.ServiceProxy("/compute_ik", GetPositionIK)
        for dist in (0.0, 0.002, 0.01, 0.05, ap["path_len"]):
            r = GetPositionIKRequest()
            r.ik_request.group_name = c.group
            r.ik_request.ik_link_name = c.ee_link
            r.ik_request.avoid_collisions = False
            r.ik_request.timeout = rospy.Duration(0.2)
            r.ik_request.pose_stamped.header.frame_id = self.group.get_planning_frame()
            r.ik_request.pose_stamped.pose = self._shifted(start, ap["n"], dist)
            code = ik(r).error_code.val
            out.append("  IK (no collision checking) at %5.1f mm along the path: %s" % (dist * 1000.0,
                                                                                     names.get(code, code)))
        out.append("  current joints (deg): %s" % np.round(np.degrees(self.group.get_current_joint_values()), 1))
        return "\n".join(out)

    @staticmethod
    def _shifted(pose, n, dist):
        out = copy.deepcopy(pose)
        out.position.x += float(n[0] * dist)
        out.position.y += float(n[1] * dist)
        out.position.z += float(n[2] * dist)
        return out

    # ---- 3. run ---------------------------------------------------------------------------------------------------
    def _travel(self, p0, n):
        p, _ = self._tf(self.cfg.base_frame, self.cfg.rod_base_frame, timeout=0.1)   # never block during the motion
        return float((p - p0) @ n)

    def run(self, execute=False):
        c = self.cfg
        ap = self.compute_approach()
        rospy.loginfo("Rod length %.3f m. Closest points: rod ell = %.3f m, pole height m = %.3f m. "
                      "Distance axis<->rod %.1f mm, to touching %.1f mm.",
                      ap["rod_length"], ap["ell"], ap["m"], ap["distance"] * 1000.0, ap["d_contact"] * 1000.0)
        rospy.loginfo("Approach direction n (base_link) = %s", np.round(ap["n"], 4))
        self._publish_markers(ap)
        plan, duration = self.plan_path(ap)
        rospy.loginfo("Planned straight path of %.1f mm at %.1f mm/s (%.1f s, %d waypoints), %s.",
                      ap["path_len"] * 1000.0, c.speed * 1000.0, duration, len(plan.joint_trajectory.points),
                      "stops at the first F/T contact" if c.use_ft else "no F/T: ends at the nominal contact position")
        result = {"ell": ap["ell"], "m": ap["m"], "n": ap["n"].tolist(), "distance": ap["distance"],
                  "expected_travel": ap["d_contact"], "path_length": ap["path_len"], "duration": duration}
        if not execute:
            rospy.logwarn("DRY RUN: nothing was sent to the robot (execute:=true to move). "
                          "Check the markers in RViz (topic ~markers).")
            result["status"] = "dry_run"
            return result

        if not c.use_ft:
            self._moving = True
            try:
                ok = self.group.execute(plan, wait=True)
            finally:
                self._moving = False
            result["status"] = "reached_nominal" if ok else "execution_failed"
            return result
        return self._guarded_motion(ap, plan, duration, result)

    def _guarded_motion(self, ap, plan, duration, result):
        c = self.cfg
        n = ap["n"]
        if self.ft is None:
            self.ft = FTMonitor(c.ft_topic, c.ft_frame)

        # expected force direction: opposite to the motion, expressed in the sensor frame
        _, R_ft_base = self._tf(c.ft_frame, c.base_frame)
        e_sensor = R_ft_base @ (-c.ft_sign * n)
        rospy.loginfo("Expected contact-force direction in %s: %s (ft_sign = %+.0f)", c.ft_frame,
                      np.round(e_sensor, 3), c.ft_sign)

        f0, f_std, tq0, count = self.ft.collect(c.baseline_time)
        rospy.loginfo("F/T baseline (%d samples): force %s N, noise %s N", count, np.round(f0, 3), np.round(f_std, 4))
        if float(np.max(f_std)) > c.baseline_max_std:
            raise ApproachError("F/T baseline is noisy (std %.3f N > %.3f): is the robot still?"
                                % (float(np.max(f_std)), c.baseline_max_std))
        det = ContactDetector(f0, e_sensor, c.f_contact, c.f_abort, c.debounce)

        p0, _ = self._tf(c.base_frame, c.rod_base_frame)
        self.ft.detector = det
        reason = None
        t_start = time.time()
        self._moving = True
        try:
            self.group.execute(plan, wait=False)
            rate = rospy.Rate(200)
            while not rospy.is_shutdown():
                if det.event.is_set():
                    reason = det.reason
                    break
                if self.ft.age() > c.ft_timeout:
                    reason = "ft_timeout"
                    break
                try:
                    travel = self._travel(p0, n)
                except (ApproachError, tf2_ros.TransformException):
                    reason = "tf_error"
                    break
                elapsed = time.time() - t_start
                if travel >= ap["path_len"] - 0.0005:
                    reason = "end_of_path"
                    break
                if elapsed > 4.0 and travel < 0.001:
                    reason = "no_motion"
                    break
                if elapsed > duration + 5.0:
                    reason = "timeout"
                    break
                rate.sleep()
            if reason is None:
                reason = "shutdown"
            travel_at_stop = self._safe_travel(p0, n)
        finally:
            self._moving = False
            self.group.stop()
            self.ft.detector = None
        rospy.sleep(0.5)
        travel_final = self._safe_travel(p0, n)

        result.update({"reason": reason, "travel_at_stop": travel_at_stop, "travel_final": travel_final})
        if reason == ContactDetector.CONTACT:
            offset = ap["d_contact"] - travel_final
            result.update({"status": "contact", "force_delta": det.df.tolist(), "force_along_expected": det.along})
            cosang = float(det.df @ det.e / max(np.linalg.norm(det.df), 1e-9))
            rospy.loginfo("CONTACT after %.1f mm of travel (nominal %.1f mm): the pole is %.1f mm %s than modelled.",
                          travel_final * 1000.0, ap["d_contact"] * 1000.0, abs(offset) * 1000.0,
                          "closer" if offset > 0 else "farther")
            rospy.loginfo("Force change at contact %s N (%.2f N along the expected direction, angle to it %.0f deg)",
                          np.round(det.df, 3), det.along, math.degrees(math.acos(max(-1.0, min(1.0, cosang)))))
            if cosang < 0.5:
                rospy.logwarn("the force direction differs by more than 60 deg from the expected one")
        elif reason == ContactDetector.ABORT:
            result["status"] = "aborted"
            hint = (" The force is OPPOSITE to the expected direction: try ft_sign:=%+.0f." % -c.ft_sign) \
                if det.along is not None and det.along < 0 else ""
            rospy.logerr("ABORT: force change %.2f N (> f_abort %.2f N), %.2f N along the expected direction, "
                         "after %.1f mm.%s", float(np.linalg.norm(det.df)), c.f_abort, det.along,
                         travel_final * 1000.0, hint)
        elif reason == "end_of_path":
            result["status"] = "no_contact"
            rospy.logerr("NO CONTACT detected over the whole path (%.1f mm, max force rise along the expected direction "
                         "%.2f N): the pole is not where the model says, or the F/T sign/threshold is wrong.",
                         travel_final * 1000.0, det.max_along)
        else:
            result["status"] = "aborted"
            rospy.logerr("ABORT (%s) after %.1f mm of travel; the motion was stopped.", reason, travel_final * 1000.0)
        return result

    def _safe_travel(self, p0, n):
        try:
            return self._travel(p0, n)
        except (ApproachError, tf2_ros.TransformException):
            return float("nan")
