import math
from typing import Dict, List, Tuple

import numpy as np

from scenarios import build_scenario
from dn_controller import (
    logistic_alpha,
    dsdt_value,
    zone_name,
    zone_code,
    zone_keep_count,
    speed_scale_for_zone,
)


# ============================================================
# ВСПОМОГАТЕЛЬНАЯ МАТЕМАТИКА
# ============================================================

def norm(v: np.ndarray) -> float:
    return float(np.linalg.norm(v))


def unit(v: np.ndarray) -> np.ndarray:
    n = norm(v)
    if n < 1e-12:
        return np.zeros_like(v)
    return v / n


def clamp(x: float, a: float, b: float) -> float:
    return max(a, min(b, x))


def angle_of(vec: np.ndarray) -> float:
    return math.atan2(vec[1], vec[0])


def wrap_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def rotate(vec: np.ndarray, ang: float) -> np.ndarray:
    c = math.cos(ang)
    s = math.sin(ang)
    return np.array([c * vec[0] - s * vec[1], s * vec[0] + c * vec[1]], dtype=float)


# ============================================================
# ΔN ДИАГНОСТИКА
# ============================================================

def compute_delta_n_components(
    cfg,
    pos: np.ndarray,
    vel: np.ndarray,
    agents: List[np.ndarray],
    prev_local_cost: float,
    step_idx: int
) -> Tuple[float, np.ndarray, float]:
    to_goal = np.array(cfg.robot.goal, dtype=float) - pos
    dist_goal = norm(to_goal)
    dir_goal = unit(to_goal)

    # zN1 — ошибка следования цели
    heading_err = abs(wrap_angle(angle_of(vel) - angle_of(dir_goal))) / math.pi
    zN1 = clamp(0.55 * heading_err + 0.45 * min(dist_goal / 10.0, 1.0), 0.0, 1.0)

    # zN2 — приращение локальной стоимости
    local_cost = 0.0
    for a in agents:
        d = norm(a - pos)
        if d < cfg.robot.influence_radius:
            local_cost += (cfg.robot.influence_radius - d) / cfg.robot.influence_radius
    zN2 = clamp(abs(local_cost - prev_local_cost), 0.0, 1.0)

    # zN3 — плотность динамических препятствий
    # Даже 1 близкий агент даёт высокий вклад
    count_close = sum(norm(a - pos) < cfg.robot.influence_radius for a in agents)
    zN3 = clamp(count_close / cfg.diagnostics.density_norm_count, 0.0, 1.0)

    # zN4 — panic proximity / TTC-like proxy
    # Усиленная реакция на опасную близость
    ttc_terms = []
    panic_terms = []

    for a in agents:
        d = norm(a - pos)
        if d < cfg.robot.influence_radius:
            ttc_terms.append((cfg.robot.influence_radius - d) / cfg.robot.influence_radius)

        if d < cfg.diagnostics.panic_proximity_dist:
            panic_terms.append(
                (cfg.diagnostics.panic_proximity_dist - d) / cfg.diagnostics.panic_proximity_dist
            )

    base_ttc = max(ttc_terms) if ttc_terms else 0.0
    panic_boost = max(panic_terms) if panic_terms else 0.0
    zN4 = clamp(0.55 * base_ttc + 0.45 * panic_boost, 0.0, 1.0)

    # zN5 — небольшой диагностический шум
    zN5 = clamp(
        cfg.diagnostics.zN5_base + cfg.diagnostics.zN5_amp * math.sin(cfg.diagnostics.zN5_freq * step_idx),
        0.0,
        1.0,
    )

    z = np.array([zN1, zN2, zN3, zN4, zN5], dtype=float)
    delta_n = float(np.linalg.norm(cfg.diagnostics.wN * z))
    delta_n = clamp(delta_n, 0.0, 1.2)

    return delta_n, z, local_cost


# ============================================================
# ΔD ДИАГНОСТИКА
# ============================================================

def compute_delta_d_from_candidates(
    cfg,
    candidates: List[dict],
    chosen_idx: int,
    prev_turn_sign: int,
    recovery_flag: bool,
    global_dir: np.ndarray
) -> Tuple[float, np.ndarray, int]:
    chosen_turn = candidates[chosen_idx]["turn_deg"]

    if chosen_turn > 1e-6:
        turn_sign = 1
    elif chosen_turn < -1e-6:
        turn_sign = -1
    else:
        turn_sign = 0

    # zD1 — смена знака поворота
    zD1 = 1.0 if (prev_turn_sign != 0 and turn_sign != 0 and prev_turn_sign != turn_sign) else 0.0

    # zD2 — recovery activation
    zD2 = 1.0 if recovery_flag else 0.0

    # zD3 — расхождение между лучшими альтернативами
    if len(candidates) >= 2:
        d1 = unit(candidates[0]["vel_next"])
        d2 = unit(candidates[1]["vel_next"])
        zD3 = clamp(0.5 * norm(d1 - d2), 0.0, 1.0)
    else:
        zD3 = 0.0

    # zD4 — расхождение глобального и выбранного направлений
    chosen_dir = unit(candidates[chosen_idx]["vel_next"])
    zD4 = clamp(abs(wrap_angle(angle_of(chosen_dir) - angle_of(global_dir))) / math.pi, 0.0, 1.0)

    # zD5 — разброс управляющих команд
    turns = np.array([c["turn_deg"] for c in candidates], dtype=float)
    if len(turns) > 1:
        zD5 = clamp(np.std(turns) / 28.0, 0.0, 1.0)
    else:
        zD5 = 0.0

    z = np.array([zD1, zD2, zD3, zD4, zD5], dtype=float)
    delta_d = float(np.linalg.norm(cfg.diagnostics.wD * z))
    delta_d = clamp(delta_d, 0.0, 1.2)

    return delta_d, z, turn_sign


# ============================================================
# ОЦЕНКА КАНДИДАТОВ ЛОКАЛЬНОГО ДВИЖЕНИЯ
# ============================================================

def evaluate_candidates(
    cfg,
    pos: np.ndarray,
    vel: np.ndarray,
    agents: List[np.ndarray],
    prev_turn_sign: int,
    mode: str,
    zone_hint: str
) -> List[dict]:
    to_goal = np.array(cfg.robot.goal, dtype=float) - pos
    dir_goal = unit(to_goal)

    # Скорость
    base_speed = cfg.robot.max_speed
    if mode == "dn":
        base_speed *= speed_scale_for_zone(cfg, zone_hint)

    # Выбор весов
    if mode == "baseline":
        progress_weight = cfg.control.baseline_progress_weight
        global_alignment_weight = cfg.control.baseline_global_alignment_weight
        obstacle_weight = cfg.control.baseline_obstacle_weight
        soft_clearance_weight = cfg.control.baseline_soft_clearance_weight
        soft_clearance_dist = cfg.control.baseline_soft_clearance_dist
        recovery_penalty_value = cfg.control.recovery_penalty_baseline
        osc_penalty_value = cfg.control.osc_penalty_baseline

    else:
        if zone_hint == "номинальная":
            progress_weight = cfg.control.dn_progress_weight_nominal
            global_alignment_weight = cfg.control.dn_global_alignment_weight_nominal
            obstacle_weight = cfg.control.dn_obstacle_weight_nominal
            soft_clearance_weight = cfg.control.dn_soft_clearance_weight_nominal
            soft_clearance_dist = cfg.control.dn_soft_clearance_dist_nominal

        elif zone_hint == "реактивная":
            progress_weight = cfg.control.dn_progress_weight_reactive
            global_alignment_weight = cfg.control.dn_global_alignment_weight_reactive
            obstacle_weight = cfg.control.dn_obstacle_weight_reactive
            soft_clearance_weight = cfg.control.dn_soft_clearance_weight_reactive
            soft_clearance_dist = cfg.control.dn_soft_clearance_dist_reactive

        elif zone_hint == "конфликтная":
            progress_weight = cfg.control.dn_progress_weight_conflict
            global_alignment_weight = cfg.control.dn_global_alignment_weight_conflict
            obstacle_weight = cfg.control.dn_obstacle_weight_conflict
            soft_clearance_weight = cfg.control.dn_soft_clearance_weight_conflict
            soft_clearance_dist = cfg.control.dn_soft_clearance_dist_conflict

        else:  # критическая
            progress_weight = cfg.control.dn_progress_weight_critical
            global_alignment_weight = cfg.control.dn_global_alignment_weight_critical
            obstacle_weight = cfg.control.dn_obstacle_weight_critical
            soft_clearance_weight = cfg.control.dn_soft_clearance_weight_critical
            soft_clearance_dist = cfg.control.dn_soft_clearance_dist_critical

        recovery_penalty_value = cfg.control.recovery_penalty_dn
        osc_penalty_value = cfg.control.osc_penalty_dn

    candidates: List[dict] = []

    for turn_deg in cfg.robot.candidate_turns_deg:
        turn_rad = math.radians(turn_deg)
        v_next = rotate(unit(vel), turn_rad) * base_speed
        p_next = pos + v_next * cfg.robot.dt

        dist_now = norm(np.array(cfg.robot.goal, dtype=float) - pos)
        dist_next = norm(np.array(cfg.robot.goal, dtype=float) - p_next)
        progress = dist_now - dist_next

        align = float(np.dot(unit(v_next), dir_goal))

        min_d = min(norm(a - p_next) for a in agents) if agents else 999.0

        # Основной штраф за близость
        obstacle_penalty = 0.0
        if min_d < cfg.robot.influence_radius:
            obstacle_penalty = (cfg.robot.influence_radius - min_d) / cfg.robot.influence_radius

        # Мягкий штраф за недостаточный запас дистанции
        soft_clearance_penalty = 0.0
        if soft_clearance_dist > 0.0 and min_d < soft_clearance_dist:
            soft_clearance_penalty = (soft_clearance_dist - min_d) / soft_clearance_dist

        # Near-collision hard penalty
        recovery_flag = min_d < cfg.robot.near_collision_dist
        recovery_penalty = recovery_penalty_value if recovery_flag else 0.0

        # Oscillation penalty
        current_sign = 0
        if turn_deg > 1e-6:
            current_sign = 1
        elif turn_deg < -1e-6:
            current_sign = -1

        osc_penalty = 0.0
        if prev_turn_sign != 0 and current_sign != 0 and prev_turn_sign != current_sign:
            osc_penalty = osc_penalty_value

        score = (
            progress_weight * progress
            + global_alignment_weight * align
            - obstacle_weight * obstacle_penalty
            - soft_clearance_weight * soft_clearance_penalty
            - recovery_penalty
            - osc_penalty
        )

        candidates.append({
            "turn_deg": float(turn_deg),
            "vel_next": v_next,
            "pos_next": p_next,
            "progress": progress,
            "align": align,
            "min_d": min_d,
            "recovery_flag": recovery_flag,
            "score": score,
        })

    candidates.sort(key=lambda x: x["score"], reverse=True)
    return candidates


# ============================================================
# ДЕТЕКТОР ОСЦИЛЛЯЦИЙ
# ============================================================

def count_oscillations(cfg, turns_history: List[float], dist_series: np.ndarray) -> int:
    if len(turns_history) < 3:
        return 0

    signs: List[int] = []
    thr = cfg.robot.osc_turn_thr_deg

    for turn in turns_history:
        if turn > thr:
            signs.append(1)
        elif turn < -thr:
            signs.append(-1)
        else:
            signs.append(0)

    count = 0
    for i in range(2, len(signs)):
        a, b, c = signs[i - 2], signs[i - 1], signs[i]
        if a != 0 and b != 0 and c != 0:
            if a == c and a != b:
                if i < len(dist_series) and dist_series[i] > cfg.robot.osc_dist_goal_min:
                    count += 1
    return count


# ============================================================
# ОДИН ПРОГОН
# ============================================================

def run_episode(cfg, mode: str, scenario) -> Dict:
    assert mode in ("baseline", "dn"), "mode must be 'baseline' or 'dn'"

    np.random.seed(cfg.experiment.seed)

    pos = np.array(cfg.robot.start, dtype=float)
    vel = unit(np.array(cfg.robot.goal, dtype=float) - pos) * cfg.robot.max_speed

    traj: List[np.ndarray] = [pos.copy()]
    dist_series: List[float] = []
    delta_n_series: List[float] = []
    delta_d_series: List[float] = []
    alpha_series: List[float] = []
    dsdt_series: List[float] = []
    S_series: List[float] = []
    zone_series: List[int] = []
    keep_series: List[int] = []
    comp_d_series: List[np.ndarray] = []
    min_dist_series: List[float] = []

    prev_turn_sign = 0
    prev_local_cost = 0.0
    S = 0.0

    near_collision_count = 0
    reached_step = None
    min_agent_dist = 999.0

    turns_history: List[float] = []

    for step in range(cfg.robot.max_steps):
        agents = scenario.get_agents(step)

        delta_n, _, local_cost = compute_delta_n_components(
            cfg=cfg,
            pos=pos,
            vel=vel,
            agents=agents,
            prev_local_cost=prev_local_cost,
            step_idx=step,
        )

        # Черновая зона до вычисления ΔD
        pre_zone = zone_name(cfg, delta_n=delta_n, delta_d=0.0)

        candidates = evaluate_candidates(
            cfg=cfg,
            pos=pos,
            vel=vel,
            agents=agents,
            prev_turn_sign=prev_turn_sign,
            mode=mode,
            zone_hint=pre_zone,
        )

        if mode == "baseline":
            keep_n = cfg.control.baseline_keep_top
            kept = candidates[:keep_n]
            zone = "номинальная"
        else:
            rough_delta_d, _, _ = compute_delta_d_from_candidates(
                cfg=cfg,
                candidates=candidates[:cfg.control.dn_keep_nominal],
                chosen_idx=0,
                prev_turn_sign=prev_turn_sign,
                recovery_flag=candidates[0]["recovery_flag"],
                global_dir=unit(np.array(cfg.robot.goal, dtype=float) - pos),
            )

            zone = zone_name(cfg, delta_n=delta_n, delta_d=rough_delta_d)
            keep_n = zone_keep_count(cfg, zone)
            kept = candidates[:keep_n]

        chosen = kept[0]

        delta_d, zD, turn_sign = compute_delta_d_from_candidates(
            cfg=cfg,
            candidates=kept,
            chosen_idx=0,
            prev_turn_sign=prev_turn_sign,
            recovery_flag=chosen["recovery_flag"],
            global_dir=unit(np.array(cfg.robot.goal, dtype=float) - pos),
        )

        if mode == "dn":
            zone = zone_name(cfg, delta_n=delta_n, delta_d=delta_d)
            keep_n = zone_keep_count(cfg, zone)
            kept = candidates[:keep_n]
            chosen = kept[0]

            delta_d, zD, turn_sign = compute_delta_d_from_candidates(
                cfg=cfg,
                candidates=kept,
                chosen_idx=0,
                prev_turn_sign=prev_turn_sign,
                recovery_flag=chosen["recovery_flag"],
                global_dir=unit(np.array(cfg.robot.goal, dtype=float) - pos),
            )

            zone = zone_name(cfg, delta_n=delta_n, delta_d=delta_d)

        dsdt, alpha = dsdt_value(cfg, delta_n, delta_d)
        S += cfg.robot.dt * dsdt

        if chosen["min_d"] < cfg.robot.near_collision_dist:
            near_collision_count += 1

        min_agent_dist = min(min_agent_dist, chosen["min_d"])

        pos = chosen["pos_next"]
        vel = chosen["vel_next"]

        traj.append(pos.copy())
        prev_turn_sign = turn_sign
        prev_local_cost = local_cost

        dist_to_goal = norm(np.array(cfg.robot.goal, dtype=float) - pos)

        dist_series.append(dist_to_goal)
        delta_n_series.append(delta_n)
        delta_d_series.append(delta_d)
        alpha_series.append(alpha)
        dsdt_series.append(dsdt)
        S_series.append(S)
        zone_series.append(zone_code(zone))
        keep_series.append(len(kept))
        comp_d_series.append(zD.copy())
        min_dist_series.append(chosen["min_d"])
        turns_history.append(chosen["turn_deg"])

        if dist_to_goal <= cfg.robot.goal_tol and reached_step is None:
            reached_step = step + 1
            break

    traj_arr = np.array(traj)
    dist_arr = np.array(dist_series)
    delta_n_arr = np.array(delta_n_series)
    delta_d_arr = np.array(delta_d_series)
    alpha_arr = np.array(alpha_series)
    dsdt_arr = np.array(dsdt_series)
    S_arr = np.array(S_series)
    zone_arr = np.array(zone_series)
    keep_arr = np.array(keep_series)
    comp_d_arr = np.array(comp_d_series) if len(comp_d_series) > 0 else np.zeros((0, 5))
    min_dist_arr = np.array(min_dist_series)

    path_len = float(np.sum(np.linalg.norm(np.diff(traj_arr, axis=0), axis=1))) if len(traj_arr) > 1 else 0.0
    final_pos = traj_arr[-1]
    final_dist = norm(np.array(cfg.robot.goal, dtype=float) - final_pos)

    osc_count = count_oscillations(cfg, turns_history, dist_arr)

    zone_counts = {
        "номинальная": int(np.sum(zone_arr == 0)),
        "реактивная": int(np.sum(zone_arr == 1)),
        "конфликтная": int(np.sum(zone_arr == 2)),
        "критическая": int(np.sum(zone_arr == 3)),
    }

    return {
        "mode": mode,
        "scenario_name": cfg.experiment.scenario_name,
        "traj": traj_arr,
        "reached_step": reached_step,
        "final_pos": final_pos,
        "final_dist": final_dist,
        "path_len": path_len,
        "near_collision_count": near_collision_count,
        "osc_count": osc_count,
        "min_agent_dist": float(min_agent_dist),
        "dist_series": dist_arr,
        "delta_n_series": delta_n_arr,
        "delta_d_series": delta_d_arr,
        "alpha_series": alpha_arr,
        "dsdt_series": dsdt_arr,
        "S_series": S_arr,
        "zone_series": zone_arr,
        "zone_counts": zone_counts,
        "keep_series": keep_arr,
        "comp_d_series": comp_d_arr,
        "min_dist_series": min_dist_arr,
        "scenario_overlay": scenario.get_overlay_data(),
    }


# ============================================================
# СРАВНЕНИЕ BASELINE VS DN
# ============================================================

def run_comparison(cfg) -> Tuple[Dict, Dict]:
    scenario = build_scenario(cfg)

    baseline_result = run_episode(cfg, mode="baseline", scenario=scenario)
    dn_result = run_episode(cfg, mode="dn", scenario=scenario)

    return baseline_result, dn_result