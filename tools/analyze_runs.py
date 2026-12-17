import argparse
import csv
import json
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from uav_core.config import load_route_corrections, load_yaml
from uav_core.scenario import get_scenario

SERIES = ["#257de0", "#f47230", "#00b894", "#b0388e"]
TEXT, TEXT_2, GRID = "#191919", "#666666", "#e5e5e5"

COLUMNS = [
    ("run_dir", "Запуск"), ("scenario", "Сценарій"), ("safe_margin", "Відступ, м"),
    ("success", "Успіх"), ("planned_length_m", "Довжина план., м"),
    ("travelled_distance_m", "Пройдено, м"), ("planning_time_ms_mean", "Час план. (сер.), мс"),
    ("expanded_cells", "Розгорнуті клітини"), ("replans", "Перебудови"),
    ("orthogonal_moves", "Гориз./верт. переходи"), ("diagonal_moves", "Діаг. переходи"),
    ("turns", "Повороти"), ("mission_duration_s", "Тривалість, с"),
    ("min_distance_m", "Мін. відстань, м"), ("mean_waypoint_error_m", "Похибка (сер.), м"),
    ("max_waypoint_error_m", "Похибка (макс.), м"), ("failure", "Причина збою"),
]

SERIES_TITLES = {"T5": "T5 (без перешкоди)", "T5O": "T5O (зі статичною перешкодою)"}
T5_METRICS = [
    ("planned_length_m", "Довжина запланованого шляху, м"),
    ("expanded_cells", "Розгорнуті клітини, шт."),
    ("min_distance_m", "Мінімальна відстань (LiDAR), м"),
    ("mission_duration_s", "Тривалість місії, с"),
    ("travelled_distance_m", "Фактично пройдена відстань, м"),
    ("mean_waypoint_error_m", "Середня похибка точки, м"),
]


def load_runs(runs_dir, prefix):
    runs = []
    for name in sorted(os.listdir(runs_dir)):
        path = os.path.join(runs_dir, name)
        if prefix and not name.startswith(prefix):
            continue
        summary = os.path.join(path, "summary.json")
        if os.path.isfile(summary):
            with open(summary, encoding="utf-8") as handle:
                runs.append((path, json.load(handle)))
    return runs


def fmt(value):
    if value is None:
        return "-"
    if isinstance(value, bool):
        return "так" if value else "ні"
    if isinstance(value, float):
        return f"{value:.3f}".rstrip("0").rstrip(".")
    return str(value)


def write_tables(runs, out):
    with open(os.path.join(out, "results.csv"), "w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow([key for key, _ in COLUMNS])
        for _, summary in runs:
            writer.writerow([summary.get(key) for key, _ in COLUMNS])
    lines = ["| " + " | ".join(title for _, title in COLUMNS) + " |",
             "|" + "---|" * len(COLUMNS)]
    for _, summary in runs:
        lines.append("| " + " | ".join(fmt(summary.get(key)) for key, _ in COLUMNS) + " |")
    with open(os.path.join(out, "results.md"), "w", encoding="utf-8") as handle:
        handle.write("\n".join(lines) + "\n")


def style(ax):
    ax.spines[["top", "right"]].set_visible(False)
    ax.spines[["left", "bottom"]].set_color(TEXT_2)
    ax.tick_params(colors=TEXT_2, labelsize=9)
    ax.yaxis.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)


def plot_t5(runs, out, scenario="T5"):
    first = {}
    for _, summary in sorted(runs, key=lambda r: r[1].get("run_dir", "")):
        if summary.get("scenario") == scenario:
            first.setdefault(summary["safe_margin"], summary)
    t5 = [first[m] for m in sorted(first)]
    if len(t5) < 2:
        return None
    margins = [s["safe_margin"] for s in t5]
    fig, axes = plt.subplots(2, 3, figsize=(12, 6.5))
    for ax, (key, title) in zip(axes.flat, T5_METRICS):
        values = [s.get(key) if s.get(key) is not None else np.nan for s in t5]
        labels = [f"{m:.1f}" for m in margins]
        bars = ax.bar(labels, values, width=0.5, color=SERIES[0], edgecolor="white", linewidth=2)
        for bar, value, summary in zip(bars, values, t5):
            if np.isfinite(value):
                text = fmt(round(value, 3)) + ("" if summary.get("success") else " (збій)")
                ax.annotate(text, (bar.get_x() + bar.get_width() / 2, value),
                            xytext=(0, 3), textcoords="offset points", ha="center", fontsize=9, color=TEXT)
        ax.set_title(title, fontsize=10, color=TEXT, loc="left")
        ax.set_xlabel("Безпечний відступ, м", fontsize=9, color=TEXT_2)
        finite = [v for v in values if np.isfinite(v)]
        if finite:
            ax.set_ylim(0, max(finite) * 1.18)
        style(ax)
    title = SERIES_TITLES.get(scenario, scenario)
    fig.suptitle(f"{title}: вплив безпечного відступу (маршрут R06, алгоритм B)", fontsize=12,
                 color=TEXT, x=0.01, ha="left")
    fig.tight_layout()
    path = os.path.join(out, f"{scenario.lower()}_safe_margin.png")
    fig.savefig(path, dpi=150)
    plt.close(fig)
    return path


def read_plans(run_path):
    plans = []
    with open(os.path.join(run_path, "plans.jsonl"), encoding="utf-8") as handle:
        for line in handle:
            data = json.loads(line)
            if data.get("found") and data.get("points"):
                plans.append(data)
    return plans


def read_trajectory(run_path):
    xs, ys = [], []
    with open(os.path.join(run_path, "telemetry.csv"), encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            if row["state"] in ("NAVIGATE", "HOLD") and row["map_x"]:
                xs.append(float(row["map_x"]))
                ys.append(float(row["map_y"]))
    return xs, ys


def read_events(run_path, name):
    path = os.path.join(run_path, "events.jsonl")
    if not os.path.isfile(path):
        return []
    with open(path, encoding="utf-8") as handle:
        events = [json.loads(line) for line in handle if line.strip()]
    return [e for e in events if e.get("event") == name]


def spawned_obstacles(run_path, summary, scenarios):
    try:
        sizes = {o.name: o for o in get_scenario(scenarios, summary.get("scenario", "")).obstacles}
    except KeyError:
        sizes = {}
    result = []
    for event in read_events(run_path, "obstacle_spawned"):
        known = sizes.get(event["name"])
        sx, sy = (known.size_x, known.size_y) if known else (0.6, 0.6)
        result.append((event["x"], event["y"], sx, sy, event.get("trigger") == "during_flight"))
    return result


def run_targets(run_path, summary):
    if summary.get("targets"):
        return summary["targets"]
    route = read_events(run_path, "route")
    return route[0].get("targets") or [] if route else []


def corrected_points(run_path, summary):
    route = read_events(run_path, "route")
    targets = run_targets(run_path, summary)
    if not targets:
        return []
    sign = float(summary.get("offset_sign", 1.0))
    if route and "corrections" in route[0]:
        corrections = route[0]["corrections"]
    else:
        corrections = load_route_corrections(os.path.join(ROOT, "config", "routes.yaml"),
                                             summary.get("route", "R06"))
        start = route[0]["start"] if route else [0.0, 0.0]
        expected = [[start[0] - sign * c["offset"][0], start[1] - sign * c["offset"][1]] for c in corrections]
        used = [targets[c["point"] - 1] for c in corrections]
        if any(abs(a - b) > 1e-6 for e, u in zip(expected, used) for a, b in zip(e, u)):
            return []
    result = []
    for item in corrections:
        number, (dx, dy), (ox, oy) = item["point"], item["table"], item["offset"]
        used = targets[number - 1]
        result.append((number, (used[0] + sign * (ox - dx), used[1] + sign * (oy - dy)), used))
    return result


def plot_map(run_path, summary, scenarios, out):
    map_file = os.path.join(run_path, "map.npz")
    if not os.path.isfile(map_file):
        return None
    grid = np.load(map_file)
    data, res, origin = grid["data"], float(grid["resolution"]), grid["origin"]
    image = np.full(data.shape, 0.85)
    image[data == 0] = 1.0
    image[data >= 50] = 0.15
    extent = [origin[0], origin[0] + data.shape[1] * res, origin[1], origin[1] + data.shape[0] * res]

    fig, ax = plt.subplots(figsize=(9, 5))
    ax.imshow(image, cmap="gray", vmin=0, vmax=1, origin="lower", extent=extent, interpolation="nearest")
    plans = read_plans(run_path)
    for index, plan in enumerate(plans):
        pts = np.asarray(plan["points"])
        replanned = plan.get("trigger") == "blocked"
        ax.plot(pts[:, 0], pts[:, 1], color=SERIES[2] if replanned else SERIES[0], linewidth=2,
                linestyle="--" if replanned else "-",
                label=("Перебудований шлях" if replanned else "Запланований шлях")
                if index == next(i for i, p in enumerate(plans) if (p.get("trigger") == "blocked") == replanned)
                else None)
    xs, ys = read_trajectory(run_path)
    if xs:
        ax.plot(xs, ys, color=SERIES[1], linewidth=2, label="Фактична траєкторія")
    targets = run_targets(run_path, summary)
    for index, (x, y) in enumerate(targets):
        ax.plot(x, y, marker="o", markersize=8, color=TEXT, markeredgecolor="white", markeredgewidth=2)
        ax.annotate(f"P{index + 1}", (x, y), xytext=(6, 6), textcoords="offset points", fontsize=10, color=TEXT)
    for index, (number, table, used) in enumerate(corrected_points(run_path, summary)):
        ax.plot(*table, marker="x", markersize=9, color=SERIES[3], markeredgewidth=2,
                label="Точка за таблицею (зміщена)" if index == 0 else None)
        ax.annotate("", xy=used, xytext=table, arrowprops={"arrowstyle": "->", "color": SERIES[3]})
    labelled = set()
    for x, y, sx, sy, dynamic in spawned_obstacles(run_path, summary, scenarios):
        label = "Динамічна перешкода" if dynamic else "Статична перешкода"
        ax.add_patch(plt.Rectangle((x - sx / 2, y - sy / 2), sx, sy, facecolor="none", edgecolor=TEXT,
                                   hatch="xx" if dynamic else "//", linewidth=1.5,
                                   label=None if label in labelled else label))
        labelled.add(label)
    px = [0.0, 10.0] + [t[0] for t in targets] + xs
    py = [-1.0, 4.0] + [t[1] for t in targets] + ys
    ax.set_xlim(min(px) - 0.8, max(px) + 0.8)
    ax.set_ylim(min(py) - 0.8, max(py) + 0.8)
    ax.set_aspect("equal")
    ax.set_xlabel("x (map), м", color=TEXT_2)
    ax.set_ylabel("y (map), м", color=TEXT_2)
    ax.tick_params(colors=TEXT_2)
    title = (f"{summary.get('scenario')}: відступ {summary.get('safe_margin')} м, "
             f"offset_sign {summary.get('offset_sign', 0):+.0f}, "
             f"{'успіх' if summary.get('success') else 'збій: ' + str(summary.get('failure'))}")
    ax.set_title(title, fontsize=11, color=TEXT, loc="left")
    ax.legend(loc="upper right", fontsize=8, framealpha=0.9)
    fig.tight_layout()
    path = os.path.join(out, f"map_{os.path.basename(run_path)}.png")
    fig.savefig(path, dpi=150)
    plt.close(fig)
    return path


def main():
    parser = argparse.ArgumentParser(description='Builds the result table (Table 7 indicators) and the figures of the report from runs/*/.')
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    parser.add_argument("--runs-dir", default=os.path.join(root, "runs"))
    parser.add_argument("--prefix", default="")
    parser.add_argument("--out", default=os.path.join(root, "docs", "results"))
    args = parser.parse_args()
    os.makedirs(args.out, exist_ok=True)
    runs = load_runs(args.runs_dir, args.prefix)
    if not runs:
        print("No runs with summary.json found")
        return 1
    scenarios = load_yaml(os.path.join(root, "config", "scenarios.yaml"))
    write_tables(runs, args.out)
    produced = [plot_t5(runs, args.out, name) for name in SERIES_TITLES] + [plot_map(path, s, scenarios, args.out) for path, s in runs]
    print(f"{len(runs)} runs -> {args.out}")
    for path in filter(None, produced):
        print("  " + os.path.relpath(path, root))
    return 0


if __name__ == "__main__":
    sys.exit(main())
