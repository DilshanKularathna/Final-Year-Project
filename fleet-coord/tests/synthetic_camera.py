"""Synthetic oblique camera for testing perception without hardware.

A pinhole camera mounted high at the edge of the arena, looking down at an
angle (like a phone on a shelf or tripod). Tags are rendered at a given
height above the floor by projecting their 3D corners, so the images have
the same perspective and parallax as the real setup.
"""

from __future__ import annotations

import math

import cv2
import numpy as np


class PinholeCamera:
    def __init__(self, position=(1.5, -1.0, 2.0), look_at=(1.5, 1.0, 0.0),
                 f_px=900.0, size=(1280, 720)):
        self.w, self.h = size
        self.K = np.array([[f_px, 0, self.w / 2], [0, f_px, self.h / 2], [0, 0, 1]])
        self.C = np.asarray(position, dtype=np.float64)
        fwd = np.asarray(look_at, dtype=np.float64) - self.C
        fwd /= np.linalg.norm(fwd)
        right = np.cross(fwd, [0, 0, 1.0])
        right /= np.linalg.norm(right)
        down = np.cross(fwd, right)
        self.R = np.vstack([right, down, fwd])  # world -> camera (x right, y down, z forward)

    def project(self, pts3d) -> np.ndarray:
        P = (np.asarray(pts3d, dtype=np.float64) - self.C) @ self.R.T
        uv = P @ self.K.T
        return uv[:, :2] / uv[:, 2:3]

    def blank(self) -> np.ndarray:
        img = np.full((self.h, self.w), 200, np.uint8)
        return img


def tag_corners_3d(x, y, heading, size_m, height_m):
    """3D corners TL, TR, BR, BL; the tag's 'up' points along heading."""
    h = size_m / 2
    u = np.array([math.cos(heading), math.sin(heading)])
    r = np.array([math.sin(heading), -math.cos(heading)])  # to the tag's right
    c = np.array([x, y])
    pts = [c + h * u - h * r, c + h * u + h * r, c - h * u + h * r, c - h * u - h * r]
    return np.array([[p[0], p[1], height_m] for p in pts])


def render_tags(cam: PinholeCamera, tags, dictionary="DICT_4X4_50", size_m=0.08,
                height_m=0.12, blur=True, noise=2.0, seed=0) -> np.ndarray:
    """tags: list of (tag_id, x, y, heading). Returns a grayscale image."""
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
    img = cam.blank()
    for tag_id, x, y, th in tags:
        n = 240
        marker = cv2.aruco.generateImageMarker(d, tag_id, n)
        # white quiet zone around the marker (part of the printed sticker)
        pad = n // 4
        sticker = cv2.copyMakeBorder(marker, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
        s = sticker.shape[0]
        scale = (size_m * s / n)  # sticker physical size incl. border
        corners = cam.project(tag_corners_3d(x, y, th, scale, height_m))
        src = np.float32([[0, 0], [s - 1, 0], [s - 1, s - 1], [0, s - 1]])
        H = cv2.getPerspectiveTransform(src, corners.astype(np.float32))
        warped = cv2.warpPerspective(sticker, H, (cam.w, cam.h), flags=cv2.INTER_LINEAR,
                                     borderValue=0)
        mask = cv2.warpPerspective(np.full_like(sticker, 255), H, (cam.w, cam.h))
        img[mask > 128] = warped[mask > 128]
    if blur:
        img = cv2.GaussianBlur(img, (3, 3), 0.8)
    if noise > 0:
        rng = np.random.default_rng(seed)
        img = np.clip(img + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)
    return img
