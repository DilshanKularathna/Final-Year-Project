"""Load/save arena.json: camera source, tag dictionary, arena bounds,
robots (tag id, IP, heading offset) and the two calibrated planes."""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

from .localization import Plane


@dataclass
class RobotConfig:
    robot_id: int
    tag_id: int
    host: str
    port: int = 4210
    heading_offset_rad: float = 0.0


@dataclass
class ArenaConfig:
    path: Path
    camera_source: str
    dictionary: str
    bounds: tuple[float, float, float, float]   # x_min, x_max, y_min, y_max
    robots: dict[int, RobotConfig] = field(default_factory=dict)
    tag_plane: Plane | None = None
    floor: Plane | None = None
    raw: dict = field(default_factory=dict)

    @staticmethod
    def load(path: str | Path) -> "ArenaConfig":
        path = Path(path)
        d = json.loads(path.read_text())
        a = d["arena"]
        robots = {
            int(rid): RobotConfig(int(rid), int(r["tag_id"]), r["host"],
                                  int(r.get("port", 4210)),
                                  float(r.get("heading_offset_rad", 0.0)))
            for rid, r in d.get("robots", {}).items()
        }
        return ArenaConfig(
            path=path,
            camera_source=str(d["camera"]["source"]),
            dictionary=d.get("aruco_dictionary", "DICT_4X4_50"),
            bounds=(a["x_min"], a["x_max"], a["y_min"], a["y_max"]),
            robots=robots,
            tag_plane=Plane.from_json(d.get("tag_plane")),
            floor=Plane.from_json(d.get("floor")),
            raw=d,
        )

    def save(self) -> None:
        d = dict(self.raw)
        d["camera"] = {**d.get("camera", {}), "source": self.camera_source}
        d["aruco_dictionary"] = self.dictionary
        x0, x1, y0, y1 = self.bounds
        d["arena"] = {"x_min": x0, "x_max": x1, "y_min": y0, "y_max": y1}
        d["robots"] = {
            str(r.robot_id): {"tag_id": r.tag_id, "host": r.host, "port": r.port,
                              "heading_offset_rad": r.heading_offset_rad}
            for r in self.robots.values()
        }
        d["tag_plane"] = self.tag_plane.to_json() if self.tag_plane else None
        d["floor"] = self.floor.to_json() if self.floor else None
        self.path.write_text(json.dumps(d, indent=2))

    def robot_for_tag(self, tag_id: int) -> RobotConfig | None:
        for r in self.robots.values():
            if r.tag_id == tag_id:
                return r
        return None
