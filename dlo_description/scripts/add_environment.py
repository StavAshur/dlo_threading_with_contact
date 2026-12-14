#!/usr/bin/env python3
"""Add the experiment environment (floor, table, pole) to the MoveIt planning scene and publish the pole's edge frame.

This node never commands the robot: it only edits the planning scene and publishes TF/parameters.

What it does
  * adds the collision objects "floor", "table" and "pole" (dimensions: config/environment.yaml, loaded as ~params),
  * allows collisions for the pairs in ~acm_allow (default: rod_link <-> pole, because the rod must touch the pole),
  * publishes the static TF  base_link -> pole_edge  (origin = base of the pole axis, z axis = edge direction),
  * stores the edge on the parameter server as ~pole_edge (u, v, d, length, radius, frame),
  * stays alive; every ~recheck_period seconds it re-adds the objects if they disappeared (e.g. move_group restarted).

The virtual safety walls are NOT added here (see yaron_plan_to_gaol/scripts/add_walls.py).
"""
import sys

import rospy
import tf2_ros
from geometry_msgs.msg import Pose, TransformStamped
from moveit_msgs.msg import (AllowedCollisionEntry, AllowedCollisionMatrix, CollisionObject, PlanningScene,
                             PlanningSceneComponents)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from shape_msgs.msg import SolidPrimitive


def make_box(name, frame, center, size):
    obj = CollisionObject()
    obj.id = name
    obj.header.frame_id = frame
    prim = SolidPrimitive()
    prim.type = SolidPrimitive.BOX
    prim.dimensions = list(size)
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = center
    pose.orientation.w = 1.0
    obj.primitives.append(prim)
    obj.primitive_poses.append(pose)
    obj.operation = CollisionObject.ADD
    return obj


def make_cylinder(name, frame, center, height, radius):
    obj = CollisionObject()
    obj.id = name
    obj.header.frame_id = frame
    prim = SolidPrimitive()
    prim.type = SolidPrimitive.CYLINDER
    prim.dimensions = [0.0, 0.0]
    prim.dimensions[SolidPrimitive.CYLINDER_HEIGHT] = height
    prim.dimensions[SolidPrimitive.CYLINDER_RADIUS] = radius
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = center
    pose.orientation.w = 1.0   # cylinder axis along z = vertical
    obj.primitives.append(prim)
    obj.primitive_poses.append(pose)
    obj.operation = CollisionObject.ADD
    return obj


def acm_with_allowed(acm, pairs):
    """Return a copy of the allowed-collision matrix `acm` with every (a, b) in `pairs` set to 'collision allowed'."""
    names = list(acm.entry_names)
    table = {}
    for i, a in enumerate(names):
        table[a] = {b: bool(acm.entry_values[i].enabled[j]) for j, b in enumerate(names)}

    def ensure(n):
        if n in table:
            return
        for row in table.values():
            row[n] = False
        names.append(n)
        table[n] = {m: False for m in names}

    for a, b in pairs:
        ensure(a)
        ensure(b)
        table[a][b] = True
        table[b][a] = True

    out = AllowedCollisionMatrix()
    out.entry_names = names
    for a in names:
        entry = AllowedCollisionEntry()
        entry.enabled = [table[a][b] for b in names]
        out.entry_values.append(entry)
    out.default_entry_names = list(acm.default_entry_names)
    out.default_entry_values = list(acm.default_entry_values)
    return out


class Environment(object):
    def __init__(self):
        cfg = rospy.get_param("~")
        self.frame = cfg["frame"]
        self.acm_pairs = [tuple(p) for p in cfg.get("acm_allow", [])]
        self.recheck = float(cfg.get("recheck_period", 2.0))

        fl, tb, po = cfg["floor"], cfg["table"], cfg["pole"]

        # table: solid box, x from x_near, centered at y
        table_center = [tb["x_near"] + tb["depth"] / 2.0, tb["y"], tb["top_z"] - tb["height"] / 2.0]
        table_size = [tb["depth"], tb["width"], tb["height"]]
        # floor: thin box whose top face is at top_z
        floor_center = [fl["center_x"], fl["center_y"], fl["top_z"] - fl["thickness"] / 2.0]
        floor_size = [fl["size_x"], fl["size_y"], fl["thickness"]]
        # pole: vertical cylinder standing on the table top
        self.pole_x = tb["x_near"] + po["dist_from_near_edge"]
        self.pole_y = po["y"]
        self.pole_base_z = tb["top_z"]
        self.pole_height = po["height"]
        self.pole_radius = po["radius"]
        pole_center = [self.pole_x, self.pole_y, self.pole_base_z + self.pole_height / 2.0]

        self.objects = [
            make_box("floor", self.frame, floor_center, floor_size),
            make_box("table", self.frame, table_center, table_size),
            make_cylinder("pole", self.frame, pole_center, self.pole_height, self.pole_radius),
        ]
        self.names = [o.id for o in self.objects]

        rospy.loginfo("Waiting for the planning scene services (MoveIt must be running)...")
        rospy.wait_for_service("/get_planning_scene", timeout=120.0)
        rospy.wait_for_service("/apply_planning_scene", timeout=120.0)
        self.get_scene = rospy.ServiceProxy("/get_planning_scene", GetPlanningScene)
        self.apply_scene = rospy.ServiceProxy("/apply_planning_scene", ApplyPlanningScene)

    # ---- edge frame ---------------------------------------------------------------------------------------------
    def publish_edge(self):
        u = [self.pole_x, self.pole_y, self.pole_base_z]
        v = [self.pole_x, self.pole_y, self.pole_base_z + self.pole_height]
        rospy.set_param("~pole_edge", {"frame": self.frame, "u": u, "v": v, "d": [0.0, 0.0, 1.0],
                                       "length": self.pole_height, "radius": self.pole_radius})
        msg = TransformStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self.frame
        msg.child_frame_id = "pole_edge"
        msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = u
        msg.transform.rotation.w = 1.0
        self.tf_broadcaster = tf2_ros.StaticTransformBroadcaster()
        self.tf_broadcaster.sendTransform(msg)
        rospy.loginfo("Published TF %s -> pole_edge at (%.3f, %.3f, %.3f), edge length %.3f m",
                      self.frame, u[0], u[1], u[2], self.pole_height)

    # ---- planning scene -----------------------------------------------------------------------------------------
    def apply(self):
        comps = PlanningSceneComponents(components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)
        current = self.get_scene(comps).scene.allowed_collision_matrix

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = self.objects
        if self.acm_pairs:
            scene.allowed_collision_matrix = acm_with_allowed(current, self.acm_pairs)
        res = self.apply_scene(scene)
        if res.success:
            rospy.loginfo("Planning scene updated: %s; collisions allowed for %s", self.names, self.acm_pairs)
        else:
            rospy.logerr("apply_planning_scene reported failure")
        return res.success

    def missing(self):
        comps = PlanningSceneComponents(components=PlanningSceneComponents.WORLD_OBJECT_NAMES)
        present = [o.id for o in self.get_scene(comps).scene.world.collision_objects]
        return [n for n in self.names if n not in present]

    def run(self):
        self.publish_edge()
        self.apply()
        if self.recheck <= 0:
            rospy.spin()
            return
        rate = rospy.Rate(1.0 / self.recheck)
        while not rospy.is_shutdown():
            try:
                miss = self.missing()
                if miss:
                    rospy.logwarn("Objects %s missing from the planning scene, adding them again", miss)
                    self.apply()
            except rospy.ServiceException as exc:
                rospy.logwarn("Planning scene service call failed: %s", exc)
            rate.sleep()


def main():
    rospy.init_node("dlo_environment")
    try:
        Environment().run()
    except rospy.ROSInterruptException:
        pass


if __name__ == "__main__":
    main()
    sys.exit(0)
