"""F/T sensor access: latest sample, a quiet-time baseline, and the contact detector that runs on every sample."""
import threading

import numpy as np
import rospy
import rostopic


class FTMonitor(object):
    """Subscribes to the F/T topic (geometry_msgs/WrenchStamped or Wrench, type detected automatically).

    The readings are assumed to be expressed in `expected_frame` (the F/T measurement frame of the URDF).
    If a `detector` is set it is fed every sample from the subscriber thread.
    """

    def __init__(self, topic, expected_frame=None, wait=5.0):
        self.topic = topic
        self.expected_frame = expected_frame
        self.latest = None            # (receive time, force[3], torque[3])
        self.detector = None
        self._lock = threading.Lock()
        self._rec = None
        self._frame_warned = False

        msg_class = None
        t_end = rospy.get_time() + wait
        while msg_class is None and not rospy.is_shutdown():
            msg_class = rostopic.get_topic_class(topic, blocking=False)[0]
            if msg_class is None:
                if rospy.get_time() > t_end:
                    raise RuntimeError("F/T topic %s is not published (is the Bota sensor running?)" % topic)
                rospy.sleep(0.2)
        self._sub = rospy.Subscriber(topic, msg_class, self._callback, queue_size=100)

    def _callback(self, msg):
        wrench = msg.wrench if hasattr(msg, "wrench") else msg
        if hasattr(msg, "header") and self.expected_frame and not self._frame_warned \
                and msg.header.frame_id.lstrip("/") != self.expected_frame:
            self._frame_warned = True
            rospy.logwarn("F/T messages carry frame_id '%s'; the readings are assumed to be expressed in '%s'",
                          msg.header.frame_id, self.expected_frame)
        now = rospy.get_time()
        f = np.array([wrench.force.x, wrench.force.y, wrench.force.z])
        tq = np.array([wrench.torque.x, wrench.torque.y, wrench.torque.z])
        self.latest = (now, f, tq)
        with self._lock:
            if self._rec is not None:
                self._rec.append((f, tq))
        det = self.detector
        if det is not None:
            det.update(now, f)

    def age(self):
        """Seconds since the last sample arrived (inf if none yet)."""
        latest = self.latest
        return float("inf") if latest is None else rospy.get_time() - latest[0]

    def collect(self, duration):
        """Record for `duration` seconds. Returns (mean force, std force, mean torque, number of samples)."""
        with self._lock:
            self._rec = []
        rospy.sleep(duration)
        with self._lock:
            rec, self._rec = self._rec, None
        if len(rec) < 10:
            raise RuntimeError("only %d F/T samples in %.1f s (is the sensor publishing?)" % (len(rec), duration))
        F = np.array([r[0] for r in rec])
        T = np.array([r[1] for r in rec])
        return F.mean(axis=0), F.std(axis=0), T.mean(axis=0), len(rec)


class ContactDetector(object):
    """Detects contact as a force rise along the expected direction, relative to a baseline.

    contact: (f - baseline) . e > f_contact, continuously for `debounce` seconds   (e = expected force direction)
    abort:   |f - baseline| > f_abort in ANY direction (also catches a wrong sign convention / unexpected contact)
    After one of them fires, `event` is set and `reason`, `df`, `along` hold the values at that moment.
    """
    CONTACT = "contact"
    ABORT = "abort"

    def __init__(self, baseline, direction, f_contact, f_abort, debounce):
        self.f0 = np.asarray(baseline, dtype=float)
        e = np.asarray(direction, dtype=float)
        self.e = e / np.linalg.norm(e)
        self.f_contact = float(f_contact)
        self.f_abort = float(f_abort)
        self.debounce = float(debounce)
        self.event = threading.Event()
        self.reason = None
        self.df = None
        self.along = None
        self.max_along = 0.0
        self._since = None

    def update(self, t, f):
        if self.event.is_set():
            return
        df = f - self.f0
        along = float(df @ self.e)
        self.max_along = max(self.max_along, along)
        if float(np.linalg.norm(df)) > self.f_abort:
            self.df, self.along, self.reason = df, along, self.ABORT
            self.event.set()
        elif along > self.f_contact:
            if self._since is None:
                self._since = t
            elif t - self._since >= self.debounce:
                self.df, self.along, self.reason = df, along, self.CONTACT
                self.event.set()
        else:
            self._since = None
