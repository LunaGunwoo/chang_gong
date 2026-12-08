"""Convert exported state and transition CSVs into offline diagnostic and training data."""
import argparse
from collections import defaultdict, Counter
import csv
import json
import math
from pathlib import Path
import statistics


DYNAMICS_FEATURES = (
    "speed_mps", "yaw_rate_dps", "speed_valid", "yaw_rate_valid",
    "steering", "throttle", "active_dt_s",
)
DYNAMICS_LABELS = ("delta_forward_m", "delta_left_m", "delta_yaw_deg")
POLICY_FEATURES = (
    "goal_forward_m", "goal_left_m", "goal_distance_m",
    "heading_error_sin", "heading_error_cos", "speed_mps", "yaw_rate_dps",
    "speed_valid", "yaw_rate_valid",
)


def numeric(row, key, optional=False):
    raw = row.get(key)
    if optional and not raw:
        return None
    value = float(raw)
    if not math.isfinite(value):
        raise ValueError(key)
    return value


def read_rows(path, mode):
    if path is None:
        return []
    with path.open(newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        if not reader.fieldnames or "mode" not in reader.fieldnames:
            raise ValueError(f"{path.name} needs the telemetry export's mode field")
        return [row for row in reader if row["mode"] == mode]


def episode_key(row):
    episode = row.get("episode")
    run_id = row.get("run_id")
    if not episode:
        return None
    return f"{run_id}:{episode}" if run_id else episode


def body_xy(x, y, yaw_deg):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return x * c + y * s, -x * s + y * c


def convert(transitions):
    motion_rows, policy_rows = [], []
    rejected = 0
    for row in transitions:
        try:
            episode = episode_key(row)
            if episode is None:
                raise ValueError("missing episode")
            t0, t1 = numeric(row, "state_t_ms"), numeric(row, "next_t_ms")
            ack = numeric(row, "action_ack_ms")
            dt, active_dt = (t1 - t0) / 1000, (t1 - ack) / 1000
            steering = numeric(row, "steering")
            throttle = numeric(row, "throttle_pct") / 100
            if not (0 < active_dt <= dt <= 0.6 and t0 <= ack
                    and -1 <= steering <= 1 and -1 <= throttle <= 1):
                raise ValueError("invalid transition timing or output")
            x, y, yaw = (numeric(row, name) for name in ("state_x_m", "state_y_m", "state_yaw_deg"))
            speed = numeric(row, "state_speed_mps", optional=True)
            rate = numeric(row, "state_yaw_rate_dps", optional=True)
            nx, ny, nyaw = (numeric(row, name) for name in ("next_x_m", "next_y_m", "next_yaw_deg"))
            forward, left = body_xy(nx - x, ny - y, yaw)
            gx = numeric(row, "state_target_x_m", optional=True)
            gy = numeric(row, "state_target_y_m", optional=True)
            shared = {"episode": episode, "seq": row["seq"],
                      "speed_mps": speed or 0., "yaw_rate_dps": rate or 0.,
                      "speed_valid": int(speed is not None), "yaw_rate_valid": int(rate is not None),
                      "steering": steering, "throttle": throttle}
            motion_rows.append({
                **shared, "state_t_ms": t0, "dt_s": dt, "active_dt_s": active_dt,
                "delta_forward_m": forward, "delta_left_m": left,
                "delta_yaw_deg": (nyaw - yaw + 180) % 360 - 180,
            })
            if gx is not None and gy is not None:
                along, across = body_xy(gx - x, gy - y, yaw)
                angle = math.atan2(across, along)
                policy_rows.append({
                    **shared, "goal_forward_m": along, "goal_left_m": across,
                    "goal_distance_m": math.hypot(along, across),
                    "heading_error_sin": math.sin(angle), "heading_error_cos": math.cos(angle),
                })
        except (ValueError, TypeError, KeyError):
            rejected += 1
    return motion_rows, policy_rows, rejected


def distribution(values):
    if not values:
        return None
    ordered = sorted(values)
    return {
        "count": len(ordered),
        "median": statistics.median(ordered),
        "p95": ordered[math.ceil(len(ordered) * .95) - 1],
        "max": ordered[-1],
    }


def summarize(states, motion, rejected):
    diagnostics = defaultdict(list)
    episode_points = defaultdict(list)
    sources = Counter()
    stops = Counter()
    for row in states:
        sources[row.get("source", "unknown")] += 1
        episode = episode_key(row)
        if row.get("stop_reason"):
            stops[(episode, row["stop_reason"])] += 1
        for key in ("speed_mps", "vision_age_ms", "imu_age_ms", "skew_ms",
                    "position_residual_m", "yaw_residual_deg"):
            try:
                value = numeric(row, key, optional=True)
                if value is not None:
                    diagnostics[key].append(abs(value) if key in ("skew_ms", "yaw_residual_deg") else value)
            except (TypeError, ValueError):
                continue
        if episode and row.get("source") in ("camera", "fused", "predicted"):
            try:
                episode_points[episode].append(tuple(numeric(row, key) for key in ("t_ms", "x_m", "y_m")))
            except (TypeError, ValueError):
                pass

    paths = {}
    for episode, points in episode_points.items():
        points.sort()
        length = sum(math.hypot(tx - sx, ty - sy)
                     for (st, sx, sy), (tt, tx, ty) in zip(points, points[1:])
                     if 0 < tt - st <= 500)
        paths[episode] = {"observed_path_m": length, "pose_rows": len(points)}
    return {
        "state_rows": len(states), "valid_transitions": len(motion), "rejected_transitions": rejected,
        "source_counts": dict(sources),
        "measured_diagnostics": {k: distribution(v) for k, v in sorted(diagnostics.items())},
        "stop_reason_row_counts": [
            {"episode": episode, "reason": reason, "rows": count}
            for (episode, reason), count in sorted(stops.items(), key=lambda item: str(item[0]))
        ],
        "observed_paths": paths,
        "forward_actions": sum(row["throttle"] > 0 for row in motion),
        "reverse_actions": sum(row["throttle"] < 0 for row in motion),
        "neutral_actions": sum(row["throttle"] == 0 for row in motion),
    }


def fit_baseline(rows, features, labels):
    """Fit a ridge baseline; split by episode and report held-out MAE."""
    import numpy as np

    episodes = list(dict.fromkeys(row["episode"] for row in rows))
    if len(episodes) < 2 or len(rows) < 12:
        return None
    test_episodes = episodes[-max(1, len(episodes) // 5):]
    train = [row for row in rows if row["episode"] not in test_episodes]
    test = [row for row in rows if row["episode"] in test_episodes]
    if len(train) < 8 or len(test) < 2:
        return None

    def table(dataset, fields):
        return np.asarray([[r[field] for field in fields] for r in dataset], dtype=float)

    train_x, train_y = table(train, features), table(train, labels)
    mean = train_x.mean(axis=0)
    std = train_x.std(axis=0)
    std[std < 1e-8] = 1.
    centered = (train_x - mean) / std
    bias = train_y.mean(axis=0)
    weights = np.linalg.solve(centered.T @ centered + np.eye(len(features)),
                              centered.T @ (train_y - bias))
    test_x, test_y = table(test, features), table(test, labels)
    pred = (test_x - mean) / std @ weights + bias
    return {
        "features": features, "outputs": labels,
        "input_mean": mean.tolist(), "input_std": std.tolist(),
        "weights": weights.tolist(), "bias": bias.tolist(),
        "train_rows": len(train), "test_rows": len(test),
        "held_out_episodes": test_episodes,
        "test_mae": dict(zip(labels, np.abs(pred - test_y).mean(axis=0).tolist())),
        "zero_baseline_mae": dict(zip(labels, np.abs(test_y).mean(axis=0).tolist())),
    }


def write_csv(path, columns, rows):
    with path.open('x', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)


def write_json(path, value):
    with path.open('x', encoding='utf-8') as stream:
        json.dump(value, stream, indent=2, ensure_ascii=False, allow_nan=False)
        stream.write("\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--states", type=Path, help="telemetry CSV from the dashboard")
    parser.add_argument("--transitions", type=Path, help="state/action/next CSV from the dashboard")
    parser.add_argument("--mode", choices=("esp32", "mock"), default="esp32")
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--fit", action="store_true", help="fit an offline ridge baseline with NumPy")
    args = parser.parse_args()
    if not args.states and not args.transitions:
        parser.error("choose at least one input file")
    try:
        states = read_rows(args.states, args.mode)
        transitions = read_rows(args.transitions, args.mode)
        dynamics, policy, rejected = convert(transitions)
        report = summarize(states, dynamics, rejected)
        report["mode"] = args.mode
        report["imitate_rows"] = len(policy)
        models = {}
        if args.fit:
            estimates = (
                ("dynamics", dynamics, DYNAMICS_FEATURES, DYNAMICS_LABELS),
                ("imitation", policy, POLICY_FEATURES, ("steering", "throttle")),
            )
            for name, data, features, labels in estimates:
                result = fit_baseline(data, features, labels)
                if result:
                    models[name] = result
            report["fit"] = {name: "offline evaluation ready" if name in models
                             else "need more samples from multiple episodes" for name, *_ in estimates}
        args.output_dir.mkdir(parents=True, exist_ok=False)
        write_csv(args.output_dir / "dynamics.csv",
                  ("episode", "seq", "state_t_ms", "dt_s", *DYNAMICS_FEATURES, *DYNAMICS_LABELS), dynamics)
        write_csv(args.output_dir / "imitation.csv",
                  ("episode", "seq", *POLICY_FEATURES, "steering", "throttle"), policy)
        write_json(args.output_dir / "summary.json", report)
        if models:
            write_json(args.output_dir / "offline-baselines.json", models)
    except (ImportError, ValueError, OSError) as exc:
        parser.error(str(exc))
    print(json.dumps({"mode": args.mode, "state_rows": len(states),
                      "dynamics_rows": len(dynamics), "imitation_rows": len(policy),
                      "output_dir": str(args.output_dir)}, ensure_ascii=False))


if __name__ == "__main__":
    main()
