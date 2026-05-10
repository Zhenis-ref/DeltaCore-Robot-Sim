import numpy as np
import matplotlib.pyplot as plt


def plot_world(ax, cfg, result: dict, title: str) -> None:
    traj = result["traj"]
    overlay = result["scenario_overlay"]

    ax.plot(traj[:, 0], traj[:, 1], marker="o", markersize=2, label=result["mode"])
    ax.scatter(cfg.robot.start[0], cfg.robot.start[1], s=80, label="старт")
    ax.scatter(cfg.robot.goal[0], cfg.robot.goal[1], s=80, label="цель")

    xs = np.linspace(cfg.scenarios.world_xlim[0], cfg.scenarios.world_xlim[1], 160)

    if overlay["type"] == "corridor":
        for i, y in enumerate(overlay["corridor_y"]):
            ax.plot(xs, np.full_like(xs, y), linestyle="--", linewidth=1,
                    label=f"Агент {i+1}" if i < 5 else None)

    elif overlay["type"] == "wave_crossing":
        for i, y in enumerate(overlay["wave1_y"]):
            ax.plot(xs, np.full_like(xs, y), linestyle="--", linewidth=1,
                    label=f"Волна 1-{i+1}")
        for i, y in enumerate(overlay["wave2_y"]):
            ax.plot(xs, np.full_like(xs, y), linestyle=":", linewidth=1.2,
                    label=f"Волна 2-{i+1}")

    elif overlay["type"] == "internal_conflict":
        for i, spec in enumerate(overlay["agent_specs"]):
            sx, sy = spec["start"]
            vx, vy = spec["vel"]
            tx = sx + vx * 80
            ty = sy + vy * 80
            ax.plot([sx, tx], [sy, ty], linestyle="--", linewidth=1.0,
                    label=spec["name"] if i < 6 else None)

        circle = plt.Circle(
            (overlay["center_x"], overlay["center_y"]),
            overlay["center_radius"],
            color="gray",
            fill=False,
            linestyle=":",
            linewidth=1.2,
        )
        ax.add_patch(circle)

    elif overlay["type"] == "random_chaos":
        for i, spec in enumerate(overlay["agent_specs"]):
            sx, sy = spec["start"]
            tx, ty = spec["target"]
            ax.plot([sx, tx], [sy, ty], linestyle="--", linewidth=0.9,
                    label=f"Хаос {i+1}" if i < 8 else None)

    ax.plot(
        [cfg.robot.start[0], cfg.robot.goal[0]],
        [cfg.robot.start[1], cfg.robot.goal[1]],
        linestyle="--",
        color="gray",
        label="диагональ"
    )

    ax.set_xlim(*cfg.scenarios.world_xlim)
    ax.set_ylim(*cfg.scenarios.world_ylim)
    ax.set_title(title)
    ax.grid(True, alpha=0.35)
    ax.legend(loc="upper left")


def plot_comparison_dashboard(cfg, baseline: dict, dn: dict) -> None:
    fig, axes = plt.subplots(4, 2, figsize=(16, 10))
    fig.suptitle(
        f"Шаг 9: Сценарный стенд ΔN–ΔD | {cfg.experiment.scenario_name}",
        fontsize=18
    )

    plot_world(axes[0, 0], cfg, baseline, "Траектория baseline")
    plot_world(axes[0, 1], cfg, dn, "Траектория DN")

    ax = axes[1, 0]
    ax.plot(baseline["dist_series"], label="baseline")
    ax.plot(dn["dist_series"], label="dn")
    ax.set_title("Расстояние до цели")
    ax.set_xlabel("Шаг")
    ax.set_ylabel("Расстояние")
    ax.grid(True, alpha=0.35)
    ax.legend()

    ax = axes[1, 1]
    ax.plot(baseline["keep_series"], label="baseline")
    ax.plot(dn["keep_series"], label="dn")
    ax.set_title("Число удерживаемых кандидатов")
    ax.set_xlabel("Шаг")
    ax.set_ylabel("Количество")
    ax.grid(True, alpha=0.35)
    ax.legend()

    ax = axes[2, 0]
    ax.plot(dn["delta_n_series"], label="ΔN")
    ax.plot(dn["delta_d_series"], label="ΔD")
    ax.axhline(cfg.diagnostics.zone_thr_N, linestyle="--", label="порог ΔN")
    ax.axhline(cfg.diagnostics.zone_thr_D, linestyle=":", label="порог ΔD")
    ax.set_title("Диагностические сигналы DN")
    ax.set_xlabel("Шаг")
    ax.set_ylabel("Значение")
    ax.grid(True, alpha=0.35)
    ax.legend()

    ax = axes[2, 1]
    ax.plot(dn["alpha_series"], label="α")
    ax.plot(dn["dsdt_series"], label="dS/dt")
    ax.plot(dn["S_series"], label="S(t)")
    ax.set_title("Каноническое состояние DN")
    ax.set_xlabel("Шаг")
    ax.set_ylabel("Значение")
    ax.grid(True, alpha=0.35)
    ax.legend()

    ax = axes[3, 0]
    ax.step(range(len(dn["zone_series"])), dn["zone_series"], where="mid")
    ax.set_title("Фазовая зона DN во времени")
    ax.set_xlabel("Шаг")
    ax.set_ylabel("Код зоны")
    ax.set_yticks([0, 1, 2, 3])
    ax.set_yticklabels(["ном.", "реакт.", "конфл.", "крит."])
    ax.grid(True, alpha=0.35)

    ax = axes[3, 1]
    comp_d = dn["comp_d_series"]
    if len(comp_d) > 0:
        labels = ["zD1", "zD2", "zD3", "zD4", "zD5"]
        for i in range(5):
            ax.plot(comp_d[:, i], label=labels[i])
    ax.set_title("Компоненты ΔD")
    ax.set_xlabel("Шаг")
    ax.set_ylabel("Нормированное значение")
    ax.grid(True, alpha=0.35)
    ax.legend()

    plt.tight_layout()
    plt.show()