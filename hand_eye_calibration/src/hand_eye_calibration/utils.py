"""Shared helpers: 4x4 pose math and ChArUco board detection (works with the old and new OpenCV aruco API)."""
import cv2
import numpy as np


# ----------------------------------------------------------------------------- pose math
# Convention: T_a_b is the 4x4 matrix that maps points expressed in frame b into frame a
# (= "pose of b seen from a").

def rvec_tvec_to_T(rvec, tvec):
    R, _ = cv2.Rodrigues(np.asarray(rvec, dtype=float).reshape(3, 1))
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(tvec, dtype=float).reshape(3)
    return T


def inv_T(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def quat_to_R(x, y, z, w):
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_to_quat(R):
    """Rotation matrix -> quaternion (x, y, z, w)."""
    tr = np.trace(R)
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


def rot_angle_deg(R):
    c = np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)
    return float(np.degrees(np.arccos(c)))


def mean_rotation(Rs):
    """Average of rotation matrices (quaternion eigenvector method)."""
    Q = np.array([R_to_quat(R) for R in Rs])
    w, v = np.linalg.eigh(Q.T @ Q)
    q = v[:, -1]
    return quat_to_R(*q)


# ----------------------------------------------------------------------------- ChArUco
def make_board(cfg):
    ar = cv2.aruco
    dic = ar.getPredefinedDictionary(getattr(ar, cfg['dictionary']))
    sx, sy = int(cfg['squares_x']), int(cfg['squares_y'])
    sl, ml = float(cfg['square_length']), float(cfg['marker_length'])
    if hasattr(ar, 'CharucoBoard_create'):          # OpenCV 4.2 .. 4.6
        board = ar.CharucoBoard_create(sx, sy, sl, ml, dic)
    else:                                           # OpenCV >= 4.7
        board = ar.CharucoBoard((sx, sy), sl, ml, dic)
    return dic, board


class BoardDetector(object):
    """Finds the ChArUco board in a gray image and returns its pose in the camera frame."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.dic, self.board = make_board(cfg)
        self.min_corners = int(cfg.get('min_corners', 8))
        self.new_api = hasattr(cv2.aruco, 'CharucoDetector')
        if self.new_api:
            self.detector = cv2.aruco.CharucoDetector(self.board)
        if hasattr(self.board, 'getChessboardCorners'):
            self.all_corners = np.asarray(self.board.getChessboardCorners())
        else:
            self.all_corners = np.asarray(self.board.chessboardCorners)

    def detect(self, gray, K, D):
        """Returns dict(rvec, tvec, n, rms, ch_c, ch_ids, marker_c, marker_ids) or None."""
        if self.new_api:
            ch_c, ch_ids, marker_c, marker_ids = self.detector.detectBoard(gray)
            if ch_c is None or len(ch_c) < self.min_corners:
                return None
            obj, img = self.board.matchImagePoints(ch_c, ch_ids)
            ok, rvec, tvec = cv2.solvePnP(obj, img, K, D)
            if not ok:
                return None
        else:
            marker_c, marker_ids, _ = cv2.aruco.detectMarkers(gray, self.dic)
            if marker_ids is None or len(marker_ids) == 0:
                return None
            n, ch_c, ch_ids = cv2.aruco.interpolateCornersCharuco(marker_c, marker_ids, gray, self.board, K, D)
            if ch_c is None or n < self.min_corners:
                return None
            rvec = np.zeros((3, 1))
            tvec = np.zeros((3, 1))
            ok, rvec, tvec = cv2.aruco.estimatePoseCharucoBoard(ch_c, ch_ids, self.board, K, D, rvec, tvec)
            if not ok:
                return None
        ids = np.asarray(ch_ids).reshape(-1)
        proj, _ = cv2.projectPoints(self.all_corners[ids].reshape(-1, 1, 3), rvec, tvec, K, D)
        err = proj.reshape(-1, 2) - np.asarray(ch_c).reshape(-1, 2)
        rms = float(np.sqrt(np.mean(np.sum(err ** 2, axis=1))))
        return dict(rvec=np.asarray(rvec).reshape(3), tvec=np.asarray(tvec).reshape(3), n=int(len(ids)),
                    rms=rms, ch_c=ch_c, ch_ids=ch_ids, marker_c=marker_c, marker_ids=marker_ids)

    def draw(self, img, res, K, D):
        if res is None:
            return img
        if res['marker_ids'] is not None and len(res['marker_ids']):
            cv2.aruco.drawDetectedMarkers(img, res['marker_c'], res['marker_ids'])
        cv2.aruco.drawDetectedCornersCharuco(img, res['ch_c'], res['ch_ids'], (0, 255, 0))
        try:
            cv2.drawFrameAxes(img, K, D, res['rvec'].reshape(3, 1), res['tvec'].reshape(3, 1),
                              float(self.cfg['square_length']) * 2)
        except Exception:
            pass
        return img
