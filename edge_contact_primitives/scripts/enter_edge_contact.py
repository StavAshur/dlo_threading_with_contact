#!/usr/bin/env python3
"""Node: run the enter-edge-contact primitive once and exit. See edge_contact_primitives/enter_contact.py.

Parameters (private, see DEFAULTS there): execute (default false = dry run), use_ft, speed, ft_sign, f_contact, ...
CAN MOVE THE ROBOT when execute is true. Run by the user only.
"""
import sys

import moveit_commander
import rospy

from edge_contact_primitives.enter_contact import ApproachError, Config, EnterEdgeContact


def main():
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("enter_edge_contact")
    status = 1
    prim = None
    cfg = None
    try:
        cfg = Config.from_params()
        prim = EnterEdgeContact(cfg)
        result = prim.run(execute=bool(cfg.execute))
        rospy.loginfo("Result: %s", result)
        status = 0 if result["status"] in ("dry_run", "contact", "reached_nominal") else 1
    except ApproachError as exc:
        rospy.logerr("Not possible: %s", exc)
    except RuntimeError as exc:
        rospy.logerr("%s", exc)
    # keep the latched markers visible in RViz (also when the approach was refused, to see why)
    if prim is not None and not cfg.execute:
        prim.hold_markers(cfg.marker_hold)
    moveit_commander.roscpp_shutdown()
    sys.exit(status)


if __name__ == "__main__":
    main()
