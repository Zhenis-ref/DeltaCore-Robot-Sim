import math


def logistic_alpha(cfg, delta_n: float, delta_d: float) -> float:
    model = cfg.dn_model

    denom = (
        (1.0 + math.exp(-model.k * (delta_n - model.Ncrit)))
        * (delta_d ** model.p + model.eps)
    )
    return model.A / denom


def dsdt_value(cfg, delta_n: float, delta_d: float):
    alpha = logistic_alpha(cfg, delta_n, delta_d)
    dsdt = alpha * delta_n + cfg.dn_model.beta * delta_d
    return dsdt, alpha


def zone_name(cfg, delta_n: float, delta_d: float) -> str:
    """
    Фазовая зона по канонической логике:
    - номинальная
    - реактивная
    - конфликтная
    - критическая
    """
    thr_n = cfg.diagnostics.zone_thr_N
    thr_d = cfg.diagnostics.zone_thr_D

    if delta_n < thr_n and delta_d < thr_d:
        return "номинальная"

    if delta_n >= thr_n and delta_d < thr_d:
        return "реактивная"

    if delta_n < thr_n and delta_d >= thr_d:
        return "конфликтная"

    return "критическая"


def zone_code(zone: str) -> int:
    mapping = {
        "номинальная": 0,
        "реактивная": 1,
        "конфликтная": 2,
        "критическая": 3,
    }
    return mapping[zone]


def zone_keep_count(cfg, zone: str) -> int:
    if zone == "номинальная":
        return cfg.control.dn_keep_nominal
    if zone == "реактивная":
        return cfg.control.dn_keep_reactive
    if zone == "конфликтная":
        return cfg.control.dn_keep_conflict
    return cfg.control.dn_keep_critical


def speed_scale_for_zone(cfg, zone: str) -> float:
    if zone == "номинальная":
        return cfg.control.dn_speed_scale_nominal
    if zone == "реактивная":
        return cfg.control.dn_speed_scale_reactive
    if zone == "конфликтная":
        return cfg.control.dn_speed_scale_conflict
    return cfg.control.dn_speed_scale_critical