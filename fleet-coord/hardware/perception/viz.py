"""Drawing helpers: camera overlay and a top-down map of the arena."""

from __future__ import annotations

import math

import cv2
import numpy as np

COLORS = [(60, 180, 255), (80, 220, 120), (255, 140, 60), (200, 100, 255)]


def robot_color(robot_id: int):
    return COLORS[(robot_id - 1) % len(COLORS)]


class TopView:
    """Top-down image of the arena. Floor x right, y up (away from you)."""

    def __init__(self, bounds, px_per_m: float = 200.0, pad_px: int = 30):
        self.x0, self.x1, self.y0, self.y1 = bounds
        self.s = px_per_m
        self.pad = pad_px
        self.w = int((self.x1 - self.x0) * self.s) + 2 * pad_px
        self.h = int((self.y1 - self.y0) * self.s) + 2 * pad_px

    def to_px(self, x: float, y: float) -> tuple[int, int]:
        return (int(round(self.pad + (x - self.x0) * self.s)),
                int(round(self.h - self.pad - (y - self.y0) * self.s)))

    def to_floor(self, u: int, v: int) -> tuple[float, float]:
        return (self.x0 + (u - self.pad) / self.s,
                self.y0 + (self.h - self.pad - v) / self.s)

    def blank(self) -> np.ndarray:
        img = np.full((self.h, self.w, 3), 245, np.uint8)
        # 0.5 m grid
        x = math.ceil(self.x0 * 2) / 2
        while x <= self.x1 + 1e-9:
            cv2.line(img, self.to_px(x, self.y0), self.to_px(x, self.y1), (225, 225, 225), 1)
            x += 0.5
        y = math.ceil(self.y0 * 2) / 2
        while y <= self.y1 + 1e-9:
            cv2.line(img, self.to_px(self.x0, y), self.to_px(self.x1, y), (225, 225, 225), 1)
            y += 0.5
        cv2.rectangle(img, self.to_px(self.x0, self.y1), self.to_px(self.x1, self.y0), (90, 90, 90), 2)
        cv2.putText(img, "x", self.to_px(self.x1, self.y0 - 0.08), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (90, 90, 90), 1)
        cv2.putText(img, "y", self.to_px(self.x0 - 0.1, self.y1), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (90, 90, 90), 1)
        return img

    def draw_robot(self, img, robot_id, x, y, theta, stale=False, radius_m=0.085):
        c = (160, 160, 160) if stale else robot_color(robot_id)
        p = self.to_px(x, y)
        r = max(4, int(radius_m * self.s))
        cv2.circle(img, p, r, c, 2)
        tip = self.to_px(x + 1.6 * radius_m * math.cos(theta), y + 1.6 * radius_m * math.sin(theta))
        cv2.line(img, p, tip, c, 2)
        cv2.putText(img, str(robot_id), (p[0] + r, p[1] - r), cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, 2)

    def draw_target(self, img, x, y, color=(0, 0, 220)):
        p = self.to_px(x, y)
        cv2.drawMarker(img, p, color, cv2.MARKER_CROSS, 16, 2)


def draw_tags(frame, tags: dict, labels: dict | None = None):
    for tag_id, c in tags.items():
        pts = c.astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(frame, [pts], True, (0, 255, 0), 2)
        cv2.circle(frame, tuple(c[0].astype(int)), 4, (0, 0, 255), -1)  # top-left corner
        txt = labels.get(tag_id, f"tag {tag_id}") if labels else f"tag {tag_id}"
        cv2.putText(frame, txt, tuple(c[0].astype(int) + np.array([0, -8])),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)


def draw_text_lines(img, lines, origin=(10, 22), color=(20, 20, 20), bg=(255, 255, 255)):
    x, y = origin
    for line in lines:
        (w, h), _ = cv2.getTextSize(line, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 1)
        cv2.rectangle(img, (x - 4, y - h - 4), (x + w + 4, y + 4), bg, -1)
        cv2.putText(img, line, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1)
        y += h + 10
