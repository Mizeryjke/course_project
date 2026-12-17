from typing import Dict, List, Optional, Sequence, Tuple

from .metrics import travelled_distance

Point = Tuple[float, float]


def _per_goal(plans: Sequence[dict]) -> Dict[int, List[dict]]:
    grouped: Dict[int, List[dict]] = {}
    for plan in plans:
        if plan.get("found"):
            grouped.setdefault(int(plan["goal"]), []).append(plan)
    return grouped


def summarize_run(mission: dict, plans: Sequence[dict], positions: Sequence[Point],
                  min_range: Optional[float], parameters: dict) -> dict:
    grouped = _per_goal(plans)
    initial = [items[0] for _, items in sorted(grouped.items())]
    final = [items[-1] for _, items in sorted(grouped.items())]
    found = [plan for plan in plans if plan.get("found")]
    errors = mission.get("waypoint_errors") or []
    return {
        **{key: parameters.get(key) for key in ("scenario", "safe_margin", "max_speed", "tolerance",
                                                "smoothing", "offset_sign", "algorithm", "route")},
        "success": bool(mission.get("success")),
        "failure": mission.get("failure"),
        "waypoints_reached": mission.get("reached", 0),
        "waypoints_total": len(mission.get("targets") or []),
        "planned_length_m": round(sum(p["length"] for p in initial), 3),
        "planned_length_final_m": round(sum(p["length"] for p in final), 3),
        "travelled_distance_m": round(travelled_distance(list(positions)), 3),
        "planning_time_ms_total": round(sum(p["planning_time_ms"] for p in found), 2),
        "planning_time_ms_mean": round(sum(p["planning_time_ms"] for p in found) / len(found), 2)
        if found else None,
        "expanded_cells": sum(p["expanded_cells"] for p in initial),
        "expanded_cells_total": sum(p["expanded_cells"] for p in found),
        "replans": sum(len(items) - 1 for items in grouped.values()),
        "orthogonal_moves": sum(p["orthogonal_moves"] for p in initial),
        "diagonal_moves": sum(p["diagonal_moves"] for p in initial),
        "turns": sum(p["turns"] for p in initial),
        "mission_duration_s": mission.get("mission_duration_s"),
        "min_distance_m": None if min_range is None else round(min_range, 3),
        "waypoint_errors_m": errors,
        "mean_waypoint_error_m": round(sum(errors) / len(errors), 4) if errors else None,
        "max_waypoint_error_m": round(max(errors), 4) if errors else None,
    }
