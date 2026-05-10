from dataclasses import dataclass, field
from typing import Tuple, Optional
import numpy as np


@dataclass
class ExperimentConfig:
    seed: int = 101
    scenario_name: str = "random_chaos"   # corridor / wave_crossing / internal_conflict / random_chaos

    # Одиночный прогон
    enable_animation: bool = False
    show_plots: bool = True
    print_debug: bool = True

    # Пакетный прогон
    batch_enabled: bool = True
    batch_seeds: Tuple[int, ...] = (101, 202, 303, 404, 505)
    batch_scenarios: Tuple[str, ...] = ("random_chaos", "internal_conflict")
    batch_output_dir: str = "batch_outputs"

    # Если batch_enabled=False, то используется одиночный режим
    single_run_plot: bool = True


@dataclass
class RobotConfig:
    start: Tuple[float, float] = (1.6, 1.6)
    goal: Tuple[float, float] = (9.0, 9.0)

    dt: float = 0.12
    max_steps: int = 260

    max_speed: float = 0.55
    goal_tol: float = 0.12

    candidate_turns_deg: Tuple[float, ...] = (-28.0, -18.0, -10.0, 0.0, 10.0, 18.0, 28.0)

    influence_radius: float = 1.8
    near_collision_dist: float = 0.55

    osc_turn_thr_deg: float = 8.0
    osc_dist_goal_min: float = 2.0


@dataclass
class DNModelConfig:
    A: float = 10.0
    k: float = 8.0
    Ncrit: float = 0.5
    p: float = 2.0
    eps: float = 0.01
    beta: float = 0.8


@dataclass
class DiagnosticsConfig:
    wN: np.ndarray = field(default_factory=lambda: np.array([0.25, 0.15, 0.25, 0.25, 0.10], dtype=float))
    wD: np.ndarray = field(default_factory=lambda: np.array([0.30, 0.20, 0.20, 0.15, 0.15], dtype=float))

    zone_thr_N: float = 0.20
    zone_thr_D: float = 0.35

    zN5_base: float = 0.08
    zN5_amp: float = 0.03
    zN5_freq: float = 0.11

    density_norm_count: float = 1.0
    panic_proximity_dist: float = 0.60


@dataclass
class ControlConfig:
    baseline_keep_top: int = 5

    dn_keep_nominal: int = 5
    dn_keep_reactive: int = 4
    dn_keep_conflict: int = 3
    dn_keep_critical: int = 2

    baseline_progress_weight: float = 1.10
    baseline_global_alignment_weight: float = 0.18
    baseline_obstacle_weight: float = 1.55
    baseline_soft_clearance_weight: float = 0.0
    baseline_soft_clearance_dist: float = 0.0

    osc_penalty_baseline: float = 0.0
    recovery_penalty_baseline: float = 0.0

    dn_progress_weight_nominal: float = 1.00
    dn_progress_weight_reactive: float = 0.45
    dn_progress_weight_conflict: float = 0.25
    dn_progress_weight_critical: float = 0.15

    dn_global_alignment_weight_nominal: float = 0.18
    dn_global_alignment_weight_reactive: float = 0.08
    dn_global_alignment_weight_conflict: float = 0.05
    dn_global_alignment_weight_critical: float = 0.02

    dn_obstacle_weight_nominal: float = 1.55
    dn_obstacle_weight_reactive: float = 50.0
    dn_obstacle_weight_conflict: float = 65.0
    dn_obstacle_weight_critical: float = 80.0

    dn_soft_clearance_dist_nominal: float = 0.75
    dn_soft_clearance_dist_reactive: float = 1.20
    dn_soft_clearance_dist_conflict: float = 1.35
    dn_soft_clearance_dist_critical: float = 1.50

    dn_soft_clearance_weight_nominal: float = 0.0
    dn_soft_clearance_weight_reactive: float = 8.0
    dn_soft_clearance_weight_conflict: float = 14.0
    dn_soft_clearance_weight_critical: float = 18.0

    osc_penalty_dn: float = 0.42
    recovery_penalty_dn: float = 6.0

    dn_speed_scale_nominal: float = 1.00
    dn_speed_scale_reactive: float = 0.70
    dn_speed_scale_conflict: float = 0.60
    dn_speed_scale_critical: float = 0.50


@dataclass
class ScenarioConfig:
    world_xlim: Tuple[float, float] = (0.0, 10.0)
    world_ylim: Tuple[float, float] = (0.0, 10.0)

    corridor_y: Tuple[float, ...] = (5.20, 5.05, 4.90, 5.00, 5.15)
    corridor_x0: Tuple[float, ...] = (1.40, 1.10, 0.80, 1.80, 2.20)
    corridor_vx: Tuple[float, ...] = (0.065, 0.060, 0.058, 0.068, 0.070)

    wave1_y: Tuple[float, ...] = (4.72, 4.88, 5.04, 5.20, 5.36)
    wave1_x0: Tuple[float, ...] = (-2.30, -2.10, -1.90, -1.70, -1.50)
    wave1_vx: Tuple[float, ...] = (0.150, 0.150, 0.150, 0.150, 0.150)

    wave2_y: Tuple[float, ...] = (4.80, 4.96, 5.12, 5.28, 5.44)
    wave2_x0: Tuple[float, ...] = (-3.20, -3.00, -2.80, -2.60, -2.40)
    wave2_vx: Tuple[float, ...] = (0.158, 0.158, 0.158, 0.158, 0.158)

    # internal_conflict 9.3
    ic_center_x: float = 5.20
    ic_center_y: float = 5.05
    ic_center_radius: float = 1.70

    ic_h1_start: Tuple[float, float] = (0.90, 5.28)
    ic_h1_vel: Tuple[float, float] = (0.100, 0.000)

    ic_h2_start: Tuple[float, float] = (9.10, 4.82)
    ic_h2_vel: Tuple[float, float] = (-0.100, 0.000)

    ic_v1_start: Tuple[float, float] = (5.06, 0.80)
    ic_v1_vel: Tuple[float, float] = (0.000, 0.095)

    ic_v2_start: Tuple[float, float] = (5.34, 9.10)
    ic_v2_vel: Tuple[float, float] = (0.000, -0.095)

    ic_bg1_start: Tuple[float, float] = (2.80, 6.10)
    ic_bg1_vel: Tuple[float, float] = (0.065, -0.028)

    ic_bg2_start: Tuple[float, float] = (7.30, 4.00)
    ic_bg2_vel: Tuple[float, float] = (-0.065, 0.028)

    # random_chaos
    chaos_num_agents: int = 12
    chaos_spawn_margin: float = 0.35
    chaos_target_margin: float = 0.35
    chaos_speed_min: float = 0.06
    chaos_speed_max: float = 0.15
    chaos_target_jitter: float = 0.90
    chaos_center_x: float = 5.0
    chaos_center_y: float = 5.0
    chaos_center_spread: float = 1.9
    chaos_flow_types: Tuple[int, ...] = (0, 0, 0, 1, 1, 1, 2, 2, 2, 3, 3, 3)


@dataclass
class Config:
    experiment: ExperimentConfig = field(default_factory=ExperimentConfig)
    robot: RobotConfig = field(default_factory=RobotConfig)
    dn_model: DNModelConfig = field(default_factory=DNModelConfig)
    diagnostics: DiagnosticsConfig = field(default_factory=DiagnosticsConfig)
    control: ControlConfig = field(default_factory=ControlConfig)
    scenarios: ScenarioConfig = field(default_factory=ScenarioConfig)


def build_config() -> Config:
    return Config()