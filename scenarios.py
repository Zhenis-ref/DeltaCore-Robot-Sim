from dataclasses import dataclass
from typing import List, Dict
import numpy as np


@dataclass
class Scenario:
    name: str

    def get_agents(self, step: int) -> List[np.ndarray]:
        raise NotImplementedError

    def get_overlay_data(self) -> Dict:
        return {"type": self.name}


class CorridorScenario(Scenario):
    def __init__(self, cfg):
        super().__init__(name="corridor")
        self.cfg = cfg

    def get_agents(self, step: int) -> List[np.ndarray]:
        agents: List[np.ndarray] = []
        for x0, y, vx in zip(
            self.cfg.scenarios.corridor_x0,
            self.cfg.scenarios.corridor_y,
            self.cfg.scenarios.corridor_vx,
        ):
            x = x0 + vx * step
            agents.append(np.array([x, y], dtype=float))
        return agents

    def get_overlay_data(self) -> Dict:
        return {
            "type": "corridor",
            "corridor_y": list(self.cfg.scenarios.corridor_y),
            "start": list(self.cfg.robot.start),
            "goal": list(self.cfg.robot.goal),
            "xlim": list(self.cfg.scenarios.world_xlim),
            "ylim": list(self.cfg.scenarios.world_ylim),
        }


class WaveCrossingScenario(Scenario):
    def __init__(self, cfg):
        super().__init__(name="wave_crossing")
        self.cfg = cfg

    def get_agents(self, step: int) -> List[np.ndarray]:
        agents: List[np.ndarray] = []

        for x0, y, vx in zip(
            self.cfg.scenarios.wave1_x0,
            self.cfg.scenarios.wave1_y,
            self.cfg.scenarios.wave1_vx,
        ):
            x = x0 + vx * step
            agents.append(np.array([x, y], dtype=float))

        for x0, y, vx in zip(
            self.cfg.scenarios.wave2_x0,
            self.cfg.scenarios.wave2_y,
            self.cfg.scenarios.wave2_vx,
        ):
            x = x0 + vx * step
            agents.append(np.array([x, y], dtype=float))

        return agents

    def get_overlay_data(self) -> Dict:
        return {
            "type": "wave_crossing",
            "wave1_y": list(self.cfg.scenarios.wave1_y),
            "wave2_y": list(self.cfg.scenarios.wave2_y),
            "start": list(self.cfg.robot.start),
            "goal": list(self.cfg.robot.goal),
            "xlim": list(self.cfg.scenarios.world_xlim),
            "ylim": list(self.cfg.scenarios.world_ylim),
        }


class InternalConflictScenario(Scenario):
    """
    Жёсткий внутренний конфликт:
    центр специально сделан симметрично неприятным,
    чтобы и левый, и правый обход были почти одинаково плохими.
    """

    def __init__(self, cfg):
        super().__init__(name="internal_conflict")
        self.cfg = cfg

        self.agent_specs = [
            {"name": "h1", "start": np.array(cfg.scenarios.ic_h1_start, dtype=float), "vel": np.array(cfg.scenarios.ic_h1_vel, dtype=float)},
            {"name": "h2", "start": np.array(cfg.scenarios.ic_h2_start, dtype=float), "vel": np.array(cfg.scenarios.ic_h2_vel, dtype=float)},
            {"name": "v1", "start": np.array(cfg.scenarios.ic_v1_start, dtype=float), "vel": np.array(cfg.scenarios.ic_v1_vel, dtype=float)},
            {"name": "v2", "start": np.array(cfg.scenarios.ic_v2_start, dtype=float), "vel": np.array(cfg.scenarios.ic_v2_vel, dtype=float)},
            {"name": "bg1", "start": np.array(cfg.scenarios.ic_bg1_start, dtype=float), "vel": np.array(cfg.scenarios.ic_bg1_vel, dtype=float)},
            {"name": "bg2", "start": np.array(cfg.scenarios.ic_bg2_start, dtype=float), "vel": np.array(cfg.scenarios.ic_bg2_vel, dtype=float)},
        ]

    def get_agents(self, step: int) -> List[np.ndarray]:
        agents: List[np.ndarray] = []
        for spec in self.agent_specs:
            pos = spec["start"] + spec["vel"] * step
            agents.append(pos.astype(float))
        return agents

    def get_overlay_data(self) -> Dict:
        return {
            "type": "internal_conflict",
            "agent_specs": [
                {
                    "name": spec["name"],
                    "start": spec["start"].tolist(),
                    "vel": spec["vel"].tolist(),
                }
                for spec in self.agent_specs
            ],
            "center_x": self.cfg.scenarios.ic_center_x,
            "center_y": self.cfg.scenarios.ic_center_y,
            "center_radius": self.cfg.scenarios.ic_center_radius,
            "start": list(self.cfg.robot.start),
            "goal": list(self.cfg.robot.goal),
            "xlim": list(self.cfg.scenarios.world_xlim),
            "ylim": list(self.cfg.scenarios.world_ylim),
        }


class RandomChaosScenario(Scenario):
    def __init__(self, cfg):
        super().__init__(name="random_chaos")
        self.cfg = cfg
        rng = np.random.default_rng(cfg.experiment.seed)

        self.agent_specs = []

        x_min, x_max = cfg.scenarios.world_xlim
        y_min, y_max = cfg.scenarios.world_ylim

        margin_s = cfg.scenarios.chaos_spawn_margin
        margin_t = cfg.scenarios.chaos_target_margin

        cx = cfg.scenarios.chaos_center_x
        cy = cfg.scenarios.chaos_center_y
        spread = cfg.scenarios.chaos_center_spread

        flow_types = cfg.scenarios.chaos_flow_types
        n_agents = cfg.scenarios.chaos_num_agents

        if len(flow_types) != n_agents:
            raise ValueError("Длина chaos_flow_types должна совпадать с chaos_num_agents")

        for i in range(n_agents):
            flow = flow_types[i]
            speed = rng.uniform(cfg.scenarios.chaos_speed_min, cfg.scenarios.chaos_speed_max)

            if flow == 0:
                start = np.array([x_min + margin_s, rng.uniform(cy - spread, cy + spread)], dtype=float)
                target = np.array([x_max - margin_t, rng.uniform(cy - spread, cy + spread)], dtype=float)
            elif flow == 1:
                start = np.array([x_max - margin_s, rng.uniform(cy - spread, cy + spread)], dtype=float)
                target = np.array([x_min + margin_t, rng.uniform(cy - spread, cy + spread)], dtype=float)
            elif flow == 2:
                start = np.array([rng.uniform(cx - spread, cx + spread), y_min + margin_s], dtype=float)
                target = np.array([rng.uniform(cx - spread, cx + spread), y_max - margin_t], dtype=float)
            elif flow == 3:
                start = np.array([rng.uniform(cx - spread, cx + spread), y_max - margin_s], dtype=float)
                target = np.array([rng.uniform(cx - spread, cx + spread), y_min + margin_t], dtype=float)
            else:
                raise ValueError(f"Неизвестный flow type: {flow}")

            jitter = cfg.scenarios.chaos_target_jitter
            target = target + rng.uniform(-jitter, jitter, size=2)

            target[0] = np.clip(target[0], x_min + margin_t, x_max - margin_t)
            target[1] = np.clip(target[1], y_min + margin_t, y_max - margin_t)

            direction = target - start
            nrm = np.linalg.norm(direction)
            if nrm < 1e-9:
                direction = np.array([1.0, 0.0], dtype=float)
                nrm = 1.0
            velocity = direction / nrm * speed

            self.agent_specs.append({
                "start": start,
                "target": target,
                "velocity": velocity,
                "flow": flow,
            })

    def get_agents(self, step: int) -> List[np.ndarray]:
        agents: List[np.ndarray] = []
        for spec in self.agent_specs:
            pos = spec["start"] + spec["velocity"] * step
            agents.append(pos.astype(float))
        return agents

    def get_overlay_data(self) -> Dict:
        return {
            "type": "random_chaos",
            "start": list(self.cfg.robot.start),
            "goal": list(self.cfg.robot.goal),
            "xlim": list(self.cfg.scenarios.world_xlim),
            "ylim": list(self.cfg.scenarios.world_ylim),
            "agent_specs": [
                {
                    "start": spec["start"].tolist(),
                    "target": spec["target"].tolist(),
                    "flow": spec["flow"],
                }
                for spec in self.agent_specs
            ],
        }


def build_scenario(cfg) -> Scenario:
    name = cfg.experiment.scenario_name

    if name == "corridor":
        return CorridorScenario(cfg)
    if name == "wave_crossing":
        return WaveCrossingScenario(cfg)
    if name == "internal_conflict":
        return InternalConflictScenario(cfg)
    if name == "random_chaos":
        return RandomChaosScenario(cfg)

    raise ValueError(f"Неизвестный сценарий: {name}")