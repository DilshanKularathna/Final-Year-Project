"""Noisy human tracking and rangefinder perception for the warehouse model."""

from dataclasses import dataclass

import mujoco
import numpy as np


@dataclass(frozen=True)
class PerceptionSnapshot:
    human_position: np.ndarray
    human_velocity: np.ndarray
    human_intent: str
    lidar: dict[str, dict[str, float]]


class WarehousePerception:
    def __init__(self, model: mujoco.MjModel, sigma: float = 0.02, seed: int = 7):
        self.model = model
        self.sigma = float(sigma)
        self.rng = np.random.default_rng(seed)
        self.human_body_id = self._name_id(mujoco.mjtObj.mjOBJ_BODY, "human_worker")
        self.human_x_dof = self._joint_dof("human_x")
        self.human_y_dof = self._joint_dof("human_y")
        self.sensor_ids = {
            f"r{robot}": {
                direction: self._name_id(
                    mujoco.mjtObj.mjOBJ_SENSOR,
                    f"r{robot}_dist_{direction}",
                )
                for direction in ("front", "left", "right")
            }
            for robot in (1, 2, 3)
        }
        self.shelf_zones = (
            np.array([-0.05, 1.18]),
            np.array([-0.05, -1.12]),
            np.array([2.55, 2.72]),
        )
        self.packing_zone = np.array([2.2, -2.2], dtype=float)

    def _name_id(self, object_type, name: str) -> int:
        object_id = mujoco.mj_name2id(self.model, object_type, name)
        if object_id < 0:
            raise ValueError(f"Required MuJoCo object '{name}' is missing")
        return int(object_id)

    def _joint_dof(self, name: str) -> int:
        joint_id = self._name_id(mujoco.mjtObj.mjOBJ_JOINT, name)
        return int(self.model.jnt_dofadr[joint_id])

    def observe(self, data: mujoco.MjData) -> PerceptionSnapshot:
        true_position = data.xpos[self.human_body_id, :2].copy()
        true_velocity = np.array(
            [data.qvel[self.human_x_dof], data.qvel[self.human_y_dof]],
            dtype=float,
        )
        position = true_position + self.rng.normal(0.0, self.sigma, size=2)
        velocity = true_velocity + self.rng.normal(0.0, self.sigma, size=2)
        speed = float(np.linalg.norm(velocity))
        packing_distance = float(np.linalg.norm(position - self.packing_zone))
        shelf_distance = min(
            float(np.linalg.norm(position - zone)) for zone in self.shelf_zones
        )

        if packing_distance <= 0.65 and speed <= 0.12:
            intent = "REQUESTING_HELP"
        elif shelf_distance <= 0.55 and speed <= 0.12:
            intent = "SHELF_PICKING"
        elif speed > 0.12:
            intent = "WALKING"
        else:
            intent = "IDLE"

        lidar = {}
        for robot_name, directions in self.sensor_ids.items():
            readings = {}
            for direction, sensor_id in directions.items():
                address = int(self.model.sensor_adr[sensor_id])
                readings[direction] = float(data.sensordata[address])
            lidar[robot_name] = readings

        return PerceptionSnapshot(position, velocity, intent, lidar)
