"""ArUco detection and image -> floor geometry.

Two calibrated planes, both mapping image pixels to floor (x, y) in metres:
  tag_plane : the plane of the tags on top of the robots (all robots carry
              their tag at the same height). Calibrated by placing a robot on
              measured floor points. Used for robot poses.
  floor     : the floor itself. Calibrated by clicking measured floor points.
              Used later for people (feet on the floor).

Why two: with an oblique phone camera, a point 10-15 cm above the floor
appears shifted in the image. Mapping a tag through the floor calibration
puts the robot up to ~0.25 m away from its real position at the far side of
the arena. Calibrating the tag plane directly removes that error.

Floor frame convention: right-handed, metres. Standing above the arena:
x to the right, y away from you, heading theta counter-clockwise from +x.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

# Common ArUco dictionaries plus the OpenCV AprilTag families. Smaller
# dictionaries come first because their IDs are unambiguous within a family.
DICTIONARIES = [
    "DICT_4X4_50", "DICT_4X4_100", "DICT_4X4_250", "DICT_4X4_1000",
    "DICT_5X5_50", "DICT_5X5_100", "DICT_5X5_250", "DICT_5X5_1000",
    "DICT_6X6_50", "DICT_6X6_100", "DICT_6X6_250", "DICT_6X6_1000",
    "DICT_7X7_50", "DICT_7X7_100", "DICT_7X7_250", "DICT_7X7_1000",
    "DICT_ARUCO_ORIGINAL", "DICT_APRILTAG_16h5", "DICT_APRILTAG_25h9",
    "DICT_APRILTAG_36h10", "DICT_APRILTAG_36h11",
]


# ---- detection ---------------------------------------------------------------
class TagDetector:
    """ArUco detector that works with both the old (<4.7) and new OpenCV APIs."""

    def __init__(self, dictionary: str = "DICT_4X4_50"):
        self.dictionary_name = dictionary
        d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
        if hasattr(cv2.aruco, "ArucoDetector"):
            params = cv2.aruco.DetectorParameters()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self._det = cv2.aruco.ArucoDetector(d, params)
            self._old = None
        else:  # OpenCV < 4.7
            params = cv2.aruco.DetectorParameters_create()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self._det = None
            self._old = (d, params)

    def detect(self, image: np.ndarray) -> dict[int, np.ndarray]:
        """Returns {tag_id: corners (4, 2) float}, corners in ArUco order:
        top-left, top-right, bottom-right, bottom-left of the printed tag."""
        gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        if self._det is not None:
            corners, ids, _ = self._det.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self._old[0], parameters=self._old[1])
        out: dict[int, np.ndarray] = {}
        if ids is None:
            return out
        for c, i in zip(corners, ids.flatten()):
            out[int(i)] = c.reshape(4, 2).astype(np.float64)
        return out


def find_dictionary(image: np.ndarray) -> list[tuple[str, list[int]]]:
    """Try every dictionary; return those that detect something, with IDs."""
    found = []
    for name in DICTIONARIES:
        tags = TagDetector(name).detect(image)
        if tags:
            found.append((name, sorted(tags)))
    return found


# ---- planes ----------------------------------------------------------------
@dataclass
class Plane:
    """Image -> floor homography plus the points it was fitted from."""
    H: np.ndarray
    image_points: list[list[float]] = field(default_factory=list)
    floor_points: list[list[float]] = field(default_factory=list)
    rms_m: float = float("nan")

    def to_floor(self, pts: np.ndarray) -> np.ndarray:
        pts = np.asarray(pts, dtype=np.float64).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(pts, self.H).reshape(-1, 2)

    def to_image(self, floor_pts: np.ndarray) -> np.ndarray:
        pts = np.asarray(floor_pts, dtype=np.float64).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(pts, np.linalg.inv(self.H)).reshape(-1, 2)

    def to_json(self) -> dict:
        return {"H": self.H.tolist(), "image_points": self.image_points,
                "floor_points": self.floor_points, "rms_m": self.rms_m}

    @staticmethod
    def from_json(d: dict | None) -> "Plane | None":
        if not d:
            return None
        return Plane(np.array(d["H"], dtype=np.float64), d.get("image_points", []),
                     d.get("floor_points", []), d.get("rms_m", float("nan")))


def fit_plane(image_points, floor_points) -> Plane:
    """Least-squares homography from >= 4 point pairs. rms_m is the fit error
    in metres (how far, on average, the calibration points land from where
    you measured them). Use 6+ points spread over the whole arena."""
    img = np.asarray(image_points, dtype=np.float64)
    flr = np.asarray(floor_points, dtype=np.float64)
    if len(img) < 4 or len(img) != len(flr):
        raise ValueError("need >= 4 matching image/floor points")
    H, _ = cv2.findHomography(img, flr, 0)
    if H is None:
        raise ValueError("homography fit failed (points collinear?)")
    plane = Plane(H, img.tolist(), flr.tolist())
    err = plane.to_floor(img) - flr
    plane.rms_m = float(np.sqrt(np.mean(np.sum(err ** 2, axis=1))))
    return plane


# ---- poses -----------------------------------------------------------------
def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def tag_center_px(corners: np.ndarray) -> np.ndarray:
    """Image position of the tag centre (intersection of the diagonals, which
    is exact under perspective, unlike the mean of the corners)."""
    p0, p1, p2, p3 = corners
    d1, d2 = p2 - p0, p3 - p1
    A = np.array([d1, -d2]).T
    try:
        s = np.linalg.solve(A, p1 - p0)[0]
        return p0 + s * d1
    except np.linalg.LinAlgError:
        return corners.mean(axis=0)


def tag_floor_pose(plane: Plane, corners: np.ndarray) -> tuple[float, float, float]:
    """(x, y, theta_tag) on the floor. theta_tag points from the tag centre to
    the middle of the tag's top edge. Add the robot's heading_offset to get
    the robot's forward direction (calibrated by driving it forward)."""
    floor_corners = plane.to_floor(corners)
    center = floor_corners.mean(axis=0)   # exact after mapping to the plane
    top_mid = (floor_corners[0] + floor_corners[1]) / 2
    d = top_mid - center
    return float(center[0]), float(center[1]), math.atan2(d[1], d[0])


def circular_mean(angles) -> float:
    a = np.asarray(angles, dtype=np.float64)
    return math.atan2(np.mean(np.sin(a)), np.mean(np.cos(a)))
