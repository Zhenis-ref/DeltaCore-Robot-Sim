import copy
import csv
import os
from statistics import mean

import numpy as np

from config import build_config
from simulation import run_comparison
from visualization import plot_comparison_dashboard


def print_report(title: str, result: dict, mode: str) -> None:
    print(f"\n--- {title} ---")

    if result["reached_step"] is not None:
        print(f"Цель достигнута на шаге: {result['reached_step']}")
    else:
        print("Цель не достигнута")

    fx, fy = result["final_pos"]
    print(f"Финальная позиция: ({fx:.3f}, {fy:.3f})")
    print(f"Финальное расстояние до цели: {result['final_dist']:.3f}")
    print(f"Длина траектории: {result['path_len']:.3f}")
    print(f"Число near-collision: {result['near_collision_count']}")
    print(f"Число осцилляций: {result['osc_count']}")
    print(f"Среднее число кандидатов: {np.mean(result['keep_series']):.3f}")
    print(f"Минимальная дистанция до агентов: {result['min_agent_dist']:.3f}")

    if mode == "dn":
        print(f"Среднее ΔN: {np.mean(result['delta_n_series']):.3f}")
        print(f"Макс ΔN: {np.max(result['delta_n_series']):.3f}")
        print(f"Среднее ΔD: {np.mean(result['delta_d_series']):.3f}")
        print(f"Макс ΔD: {np.max(result['delta_d_series']):.3f}")
        print(f"Среднее α: {np.mean(result['alpha_series']):.3f}")
        print(f"Макс α: {np.max(result['alpha_series']):.3f}")
        print(f"Среднее dS/dt: {np.mean(result['dsdt_series']):.3f}")
        print(f"Макс dS/dt: {np.max(result['dsdt_series']):.3f}")
        print(f"Финальное S(T): {result['S_series'][-1]:.3f}")

        print("Шаги по фазовым зонам:")
        for zone_name, zone_count in result["zone_counts"].items():
            print(f"  {zone_name}: {zone_count}")


def print_comparison(baseline: dict, dn: dict) -> None:
    print("\n--- СРАВНЕНИЕ ---")
    print(f"Near-collision baseline: {baseline['near_collision_count']}")
    print(f"Near-collision DN:       {dn['near_collision_count']}")
    print(f"Осцилляции baseline:    {baseline['osc_count']}")
    print(f"Осцилляции DN:          {dn['osc_count']}")
    print(f"Среднее число кандидатов baseline: {np.mean(baseline['keep_series']):.3f}")
    print(f"Среднее число кандидатов DN:       {np.mean(dn['keep_series']):.3f}")
    print(f"Мин. дистанция baseline: {baseline['min_agent_dist']:.3f}")
    print(f"Мин. дистанция DN:       {dn['min_agent_dist']:.3f}")


def single_run(cfg) -> None:
    print("=== ШАГ 10: СЕРИЙНАЯ ВАЛИДАЦИЯ ΔN–ΔD | ОДИНОЧНЫЙ ПРОГОН ===")
    print(f"Scenario: {cfg.experiment.scenario_name}")
    print(f"Seed: {cfg.experiment.seed}")

    baseline_result, dn_result = run_comparison(cfg)

    print_report("BASELINE", baseline_result, mode="baseline")
    print_report("DN", dn_result, mode="dn")
    print_comparison(baseline_result, dn_result)

    if cfg.experiment.single_run_plot:
        plot_comparison_dashboard(cfg, baseline_result, dn_result)


def extract_row(cfg, scenario_name: str, seed: int, baseline: dict, dn: dict) -> dict:
    baseline_reached = baseline["reached_step"] is not None
    dn_reached = dn["reached_step"] is not None

    return {
        "scenario": scenario_name,
        "seed": seed,

        "baseline_reached": int(baseline_reached),
        "baseline_reached_step": baseline["reached_step"] if baseline_reached else -1,
        "baseline_final_dist": baseline["final_dist"],
        "baseline_path_len": baseline["path_len"],
        "baseline_near_collision": baseline["near_collision_count"],
        "baseline_osc": baseline["osc_count"],
        "baseline_min_agent_dist": baseline["min_agent_dist"],
        "baseline_keep_mean": float(np.mean(baseline["keep_series"])),

        "dn_reached": int(dn_reached),
        "dn_reached_step": dn["reached_step"] if dn_reached else -1,
        "dn_final_dist": dn["final_dist"],
        "dn_path_len": dn["path_len"],
        "dn_near_collision": dn["near_collision_count"],
        "dn_osc": dn["osc_count"],
        "dn_min_agent_dist": dn["min_agent_dist"],
        "dn_keep_mean": float(np.mean(dn["keep_series"])),
        "dn_max_deltaN": float(np.max(dn["delta_n_series"])) if len(dn["delta_n_series"]) else 0.0,
        "dn_max_deltaD": float(np.max(dn["delta_d_series"])) if len(dn["delta_d_series"]) else 0.0,
        "dn_zone_nominal": dn["zone_counts"]["номинальная"],
        "dn_zone_reactive": dn["zone_counts"]["реактивная"],
        "dn_zone_conflict": dn["zone_counts"]["конфликтная"],
        "dn_zone_critical": dn["zone_counts"]["критическая"],
    }


def save_csv(path: str, rows: list[dict]) -> None:
    if not rows:
        return
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def safe_mean(values: list[float]) -> float:
    return mean(values) if values else float("nan")


def scenario_summary(rows: list[dict], scenario_name: str) -> dict:
    sub = [r for r in rows if r["scenario"] == scenario_name]
    if not sub:
        return {}

    baseline_reached_rows = [r for r in sub if r["baseline_reached"] == 1]
    dn_reached_rows = [r for r in sub if r["dn_reached"] == 1]

    return {
        "scenario": scenario_name,
        "runs": len(sub),

        "baseline_reached_count": sum(r["baseline_reached"] for r in sub),
        "dn_reached_count": sum(r["dn_reached"] for r in sub),

        "baseline_not_reached_count": sum(1 - r["baseline_reached"] for r in sub),
        "dn_not_reached_count": sum(1 - r["dn_reached"] for r in sub),

        "baseline_near_collision_mean": mean(r["baseline_near_collision"] for r in sub),
        "dn_near_collision_mean": mean(r["dn_near_collision"] for r in sub),

        "baseline_osc_mean": mean(r["baseline_osc"] for r in sub),
        "dn_osc_mean": mean(r["dn_osc"] for r in sub),

        "baseline_min_agent_dist_mean": mean(r["baseline_min_agent_dist"] for r in sub),
        "dn_min_agent_dist_mean": mean(r["dn_min_agent_dist"] for r in sub),

        "baseline_path_len_mean": mean(r["baseline_path_len"] for r in sub),
        "dn_path_len_mean": mean(r["dn_path_len"] for r in sub),

        "baseline_reached_step_mean": safe_mean([r["baseline_reached_step"] for r in baseline_reached_rows]),
        "dn_reached_step_mean": safe_mean([r["dn_reached_step"] for r in dn_reached_rows]),

        "dn_keep_mean": mean(r["dn_keep_mean"] for r in sub),
        "dn_max_deltaN_mean": mean(r["dn_max_deltaN"] for r in sub),
        "dn_max_deltaD_mean": mean(r["dn_max_deltaD"] for r in sub),
        "dn_reactive_mean": mean(r["dn_zone_reactive"] for r in sub),
        "dn_conflict_mean": mean(r["dn_zone_conflict"] for r in sub),

        "dn_better_nc_count": sum(r["dn_near_collision"] < r["baseline_near_collision"] for r in sub),
        "dn_better_osc_count": sum(r["dn_osc"] < r["baseline_osc"] for r in sub),
        "dn_better_dist_count": sum(r["dn_min_agent_dist"] > r["baseline_min_agent_dist"] for r in sub),
    }


def print_summary(summary: dict) -> None:
    print("\n====================================================")
    print(f"СЦЕНАРИЙ: {summary['scenario']}")
    print(f"Прогонов: {summary['runs']}")
    print("----------------------------------------------------")
    print(f"Достижение цели:    baseline={summary['baseline_reached_count']} / {summary['runs']} | dn={summary['dn_reached_count']} / {summary['runs']}")
    print(f"Недостижение цели:  baseline={summary['baseline_not_reached_count']} / {summary['runs']} | dn={summary['dn_not_reached_count']} / {summary['runs']}")
    print(f"Near-collision mean: baseline={summary['baseline_near_collision_mean']:.3f} | dn={summary['dn_near_collision_mean']:.3f}")
    print(f"Осцилляции mean:     baseline={summary['baseline_osc_mean']:.3f} | dn={summary['dn_osc_mean']:.3f}")
    print(f"Мин. дистанция mean: baseline={summary['baseline_min_agent_dist_mean']:.3f} | dn={summary['dn_min_agent_dist_mean']:.3f}")
    print(f"Длина пути mean:     baseline={summary['baseline_path_len_mean']:.3f} | dn={summary['dn_path_len_mean']:.3f}")

    if np.isnan(summary["baseline_reached_step_mean"]):
        baseline_step_txt = "не достигнута ни разу"
    else:
        baseline_step_txt = f"{summary['baseline_reached_step_mean']:.3f}"

    if np.isnan(summary["dn_reached_step_mean"]):
        dn_step_txt = "не достигнута ни разу"
    else:
        dn_step_txt = f"{summary['dn_reached_step_mean']:.3f}"

    print(f"Шаг цели mean:       baseline={baseline_step_txt} | dn={dn_step_txt}")
    print("----------------------------------------------------")
    print(f"DN keep mean:        {summary['dn_keep_mean']:.3f}")
    print(f"DN max ΔN mean:      {summary['dn_max_deltaN_mean']:.3f}")
    print(f"DN max ΔD mean:      {summary['dn_max_deltaD_mean']:.3f}")
    print(f"DN reactive mean:    {summary['dn_reactive_mean']:.3f}")
    print(f"DN conflict mean:    {summary['dn_conflict_mean']:.3f}")
    print("----------------------------------------------------")
    print(f"DN better NC count:   {summary['dn_better_nc_count']} / {summary['runs']}")
    print(f"DN better OSC count:  {summary['dn_better_osc_count']} / {summary['runs']}")
    print(f"DN better DIST count: {summary['dn_better_dist_count']} / {summary['runs']}")
    print("====================================================")


def batch_run(cfg) -> None:
    print("=== ШАГ 10: СЕРИЙНАЯ ВАЛИДАЦИЯ ΔN–ΔD | BATCH MODE ===")
    print(f"Scenarios: {cfg.experiment.batch_scenarios}")
    print(f"Seeds: {cfg.experiment.batch_seeds}")

    out_dir = os.path.join(os.getcwd(), cfg.experiment.batch_output_dir)
    os.makedirs(out_dir, exist_ok=True)

    rows = []

    for scenario_name in cfg.experiment.batch_scenarios:
        print(f"\n########## SCENARIO: {scenario_name} ##########")

        for seed in cfg.experiment.batch_seeds:
            local_cfg = copy.deepcopy(cfg)
            local_cfg.experiment.scenario_name = scenario_name
            local_cfg.experiment.seed = seed
            local_cfg.experiment.show_plots = False
            local_cfg.experiment.single_run_plot = False

            print(f"  -> seed {seed}")
            baseline_result, dn_result = run_comparison(local_cfg)

            row = extract_row(local_cfg, scenario_name, seed, baseline_result, dn_result)
            rows.append(row)

    detailed_csv = os.path.join(out_dir, "batch_results_detailed.csv")
    save_csv(detailed_csv, rows)

    summaries = []
    for scenario_name in cfg.experiment.batch_scenarios:
        s = scenario_summary(rows, scenario_name)
        if s:
            summaries.append(s)
            print_summary(s)

    summary_csv = os.path.join(out_dir, "batch_results_summary.csv")
    save_csv(summary_csv, summaries)

    print("\nФайлы сохранены:")
    print(detailed_csv)
    print(summary_csv)


def run_post_batch_plots(cfg) -> None:
    """
    После batch рисуем representative-прогоны:
    по первому seed из списка для каждого сценария.
    """
    print("\n=== ПОСТ-БАТЧ ГРАФИКИ ===")

    chosen_seed = cfg.experiment.batch_seeds[0]

    for scenario_name in cfg.experiment.batch_scenarios:
        local_cfg = copy.deepcopy(cfg)
        local_cfg.experiment.batch_enabled = False
        local_cfg.experiment.scenario_name = scenario_name
        local_cfg.experiment.seed = chosen_seed
        local_cfg.experiment.show_plots = True
        local_cfg.experiment.single_run_plot = True

        print(f"\nГрафик для scenario={scenario_name}, seed={chosen_seed}")
        baseline_result, dn_result = run_comparison(local_cfg)
        plot_comparison_dashboard(local_cfg, baseline_result, dn_result)


def main() -> None:
    cfg = build_config()

    if cfg.experiment.batch_enabled:
        batch_run(cfg)
        run_post_batch_plots(cfg)
    else:
        single_run(cfg)


if __name__ == "__main__":
    main()