from typing import Dict, List, Tuple

import yaml

MIN_SAFE_MARGIN = 0.3
MIN_SPEED, MAX_SPEED = 0.3, 1.0
MIN_ROUTE_POINTS = 4
TIMEOUT_KEYS = ("timeout_odometry", "timeout_scan", "timeout_map", "timeout_status", "timeout_tf",
                "startup_timeout", "takeoff_timeout", "segment_timeout", "mission_timeout",
                "replan_timeout", "landing_timeout")


def validate_params(params: dict) -> dict:
    margin = params["safe_margin"]
    speed = params["max_speed"]
    if margin < MIN_SAFE_MARGIN:
        raise ValueError(f"safe_margin must be at least {MIN_SAFE_MARGIN} m")
    if not MIN_SPEED <= speed <= MAX_SPEED:
        raise ValueError(f"max_speed must be within [{MIN_SPEED}, {MAX_SPEED}] m/s")
    if params["tolerance"] <= 0:
        raise ValueError("tolerance must be positive")
    if "offset_sign" in params and params["offset_sign"] not in (1, -1):
        raise ValueError("offset_sign must be 1 or -1")
    for key in TIMEOUT_KEYS:
        if key in params and params[key] <= 0:
            raise ValueError(f"{key} must be positive")
    if "critical_distance" in params and "stop_distance" in params:
        if not 0 < params["critical_distance"] < params["stop_distance"]:
            raise ValueError("expected 0 < critical_distance < stop_distance")
    return params


def load_yaml(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict):
        raise ValueError(f"{path}: expected a mapping at the top level")
    return data


def load_params(path: str) -> dict:
    return validate_params(load_yaml(path))


def _route_entry(routes: Dict[str, list], name: str):
    if name not in routes:
        raise KeyError(f"route {name} is not defined")
    entry = routes[name]
    if isinstance(entry, dict):
        return entry.get("table") or [], entry.get("corrections") or []
    return entry, []


def _point(item, where: str) -> Tuple[float, float]:
    if len(item) != 2:
        raise ValueError(f"{where}: every point needs exactly two coordinates")
    return float(item[0]), float(item[1])


def get_route_corrections(routes: Dict[str, list], name: str) -> List[dict]:
    table, corrections = _route_entry(routes, name)
    result = []
    for item in corrections:
        number = int(item["point"])
        if not 1 <= number <= len(table):
            raise ValueError(f"route {name}: correction for a missing point {number}")
        result.append({"point": number, "table": list(_point(table[number - 1], f"route {name}")),
                       "offset": list(_point(item["offset"], f"route {name}")),
                       "reason": str(item.get("reason", ""))})
    return result


def get_route(routes: Dict[str, list], name: str) -> List[Tuple[float, float]]:
    table, _ = _route_entry(routes, name)
    points = [_point(item, f"route {name}") for item in table]
    for item in get_route_corrections(routes, name):
        points[item["point"] - 1] = tuple(item["offset"])
    if len(points) < MIN_ROUTE_POINTS:
        raise ValueError(f"route {name} must contain at least {MIN_ROUTE_POINTS} points")
    return points


def load_route(path: str, name: str) -> List[Tuple[float, float]]:
    return get_route(load_yaml(path), name)


def load_route_corrections(path: str, name: str) -> List[dict]:
    return get_route_corrections(load_yaml(path), name)


def experiment_values(base: float, step: float = 0.1):
    return [round(base - step, 3), round(base, 3), round(base + step, 3)]
