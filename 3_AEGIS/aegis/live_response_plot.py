from __future__ import annotations

import argparse
import csv
import math
import os
from pathlib import Path


def _number(row: dict[str, str], key: str) -> float:
    try:
        value = float(row.get(key, "0"))
    except (TypeError, ValueError):
        return 0.0
    return value if math.isfinite(value) else 0.0


def load_vehicle_series(
    root: Path,
    vehicle: str,
    scenario: str | None = None,
    maximum_time_s: float | None = None,
) -> dict[str, object] | None:
    paths = list(root.rglob(f"*_{vehicle}_control.csv"))
    if not paths:
        return None
    try:
        with max(paths, key=lambda path: path.stat().st_mtime).open(
            newline="", encoding="utf-8",
        ) as stream:
            rows = list(csv.DictReader(stream))
    except (OSError, csv.Error):
        return None
    rows = [row for row in rows if row.get("scenario_id")]
    if not rows:
        return None
    scenario = scenario or rows[-1]["scenario_id"]
    rows = [row for row in rows if row.get("scenario_id") == scenario]
    if not rows:
        return None
    start = _number(rows[0], "record_time_s")
    if maximum_time_s is not None:
        rows = [
            row for row in rows
            if _number(row, "record_time_s") - start <= maximum_time_s
        ]
        if not rows:
            return None

    def values(key: str) -> list[float]:
        return [_number(row, key) for row in rows]

    errors = [math.hypot(
        _number(row, "velocity_error_body_x_m_s"),
        _number(row, "velocity_error_body_y_m_s"),
    ) for row in rows]
    force_row = max(rows, key=lambda row: _number(row, "force_magnitude_n"))
    vx = max(abs(_number(row, "vx_ref_body_flu_m_s")) for row in rows)
    vy = max(abs(_number(row, "vy_ref_body_flu_m_s")) for row in rows)
    motion = (
        "vx_vy" if vx > 1e-3 and vy > 1e-3
        else "vx" if vx > 1e-3 else "vy"
    )
    return {
        "scenario": scenario,
        "phase": rows[-1].get("phase", ""),
        "motion": motion,
        "wind_class": rows[-1].get("disturbance_class", "unknown"),
        "force_n": _number(force_row, "force_magnitude_n"),
        "wind_direction_deg": math.degrees(math.atan2(
            _number(force_row, "injected_force_body_y_n"),
            _number(force_row, "injected_force_body_x_n"),
        )) % 360.0,
        "time": [_number(row, "record_time_s") - start for row in rows],
        "force_x": values("injected_force_body_x_n"),
        "force_y": values("injected_force_body_y_n"),
        "vx_ref": values("vx_ref_body_flu_m_s"),
        "vx_meas": values("vx_meas_body_flu_m_s"),
        "vy_ref": values("vy_ref_body_flu_m_s"),
        "vy_meas": values("vy_meas_body_flu_m_s"),
        "error_x": values("velocity_error_body_x_m_s"),
        "error_y": values("velocity_error_body_y_m_s"),
        "error_rate_x": values("velocity_error_rate_body_x_m_s2"),
        "error_rate_y": values("velocity_error_rate_body_y_m_s2"),
        "acceleration_setpoint_x": values(
            "vehicle_local_position_setpoint_accel_body_x_m_s2"
        ),
        "acceleration_setpoint_y": values(
            "vehicle_local_position_setpoint_accel_body_y_m_s2"
        ),
        "error": errors,
        "error_rms": math.sqrt(sum(value * value for value in errors) / len(errors)),
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--campaign", type=Path, required=True)
    parser.add_argument("--baseline", type=Path)
    parser.add_argument("--scenario")
    parser.add_argument("--condition", choices=("BASELINE", "PIPELINE"), required=True)
    parser.add_argument("--parameters", default="")
    args = parser.parse_args()
    refresh_ms = int(os.environ.get("PIPELINE_LIVE_PLOT_REFRESH_MS", "500"))

    import tkinter as tk
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    from matplotlib.figure import Figure

    window = tk.Tk()
    window.title("AEGIS paired response — body FLU")
    status = tk.StringVar(value="Waiting for runtime data…")
    tk.Label(
        window, textvariable=status, anchor="w", justify="left",
        font=("TkDefaultFont", 11), padx=8, pady=6,
    ).pack(fill="x")
    figure = Figure(figsize=(13, 11), dpi=100)
    axes = figure.subplots(5, 2, sharex="col")
    canvas = FigureCanvasTkAgg(figure, master=window)
    canvas.get_tk_widget().pack(fill="both", expand=True)
    def update() -> None:
        summaries = []
        for column, vehicle in enumerate(("A", "B")):
            force_axis = axes[0][column]
            velocity_axis = axes[1][column]
            signed_error_axis = axes[2][column]
            error_axis = axes[3][column]
            acceleration_axis = axes[4][column]
            force_axis.clear()
            velocity_axis.clear()
            signed_error_axis.clear()
            error_axis.clear()
            acceleration_axis.clear()
            data = load_vehicle_series(args.campaign, vehicle, args.scenario)
            if data is None:
                force_axis.set_title(f"UAV {vehicle} — waiting for data")
                continue
            baseline = (
                load_vehicle_series(
                    args.baseline, vehicle, data["scenario"], data["time"][-1],
                )
                if args.baseline else None
            )
            time = data["time"]
            force_axis.plot(
                time, data["force_x"], color="tab:orange", label="Fx forward",
            )
            force_axis.plot(
                time, data["force_y"], color="tab:purple", label="Fy left",
            )
            velocity_axis.plot(time, data["vx_ref"], "k--", label="vx ref")
            velocity_axis.plot(
                time, data["vy_ref"], color="0.5", linestyle="--",
                label="vy ref",
            )
            velocity_axis.plot(
                time, data["vx_meas"], color="tab:blue",
                label=f"vx {args.condition.lower()}",
            )
            velocity_axis.plot(
                time, data["vy_meas"], color="tab:green",
                label=f"vy {args.condition.lower()}",
            )
            error_axis.plot(
                time, data["error"], color="tab:green",
                label=f"error {args.condition.lower()}",
            )
            signed_error_axis.plot(
                time, data["error_x"], color="tab:blue",
                label=f"ex {args.condition.lower()}",
            )
            signed_error_axis.plot(
                time, data["error_y"], color="tab:green",
                label=f"ey {args.condition.lower()}",
            )
            acceleration_axis.plot(
                time, data["acceleration_setpoint_x"], color="tab:blue",
                label=f"ax sp {args.condition.lower()}",
            )
            acceleration_axis.plot(
                time, data["acceleration_setpoint_y"], color="tab:green",
                label=f"ay sp {args.condition.lower()}",
            )
            if baseline is not None:
                velocity_axis.plot(
                    baseline["time"], baseline["vx_meas"], "r:",
                    label="vx baseline",
                )
                velocity_axis.plot(
                    baseline["time"], baseline["vy_meas"], "m:",
                    label="vy baseline",
                )
                error_axis.plot(
                    baseline["time"], baseline["error"], "r:",
                    label="error baseline",
                )
                signed_error_axis.plot(
                    baseline["time"], baseline["error_x"], "r:",
                    label="ex baseline",
                )
                signed_error_axis.plot(
                    baseline["time"], baseline["error_y"], "m:",
                    label="ey baseline",
                )
                acceleration_axis.plot(
                    baseline["time"], baseline["acceleration_setpoint_x"],
                    "r:", label="ax sp baseline",
                )
                acceleration_axis.plot(
                    baseline["time"], baseline["acceleration_setpoint_y"],
                    "m:", label="ay sp baseline",
                )
            force_axis.set_title(
                f"UAV {vehicle} — {data['scenario']} / {data['phase']}"
            )
            force_axis.set_ylabel("force (N)")
            velocity_axis.set_ylabel("velocity (m/s)")
            signed_error_axis.set_ylabel("signed error (m/s)")
            error_axis.set_ylabel("|velocity error| (m/s)")
            acceleration_axis.set_ylabel("PX4 accel sp (m/s²)")
            acceleration_axis.set_xlabel("scenario time (s)")
            for axis in (
                force_axis, velocity_axis, signed_error_axis, error_axis,
                acceleration_axis,
            ):
                axis.grid(True, alpha=0.25)
                axis.legend(loc="upper right", fontsize=7)
            summaries.append(
                f"UAV {vehicle}: {data['scenario']} {data['motion']} "
                f"{data['wind_class']} {data['force_n']:.2f} N "
                f"@ {data['wind_direction_deg']:.1f}° body-FLU | "
                f"RMS={data['error_rms']:.3f} m/s"
                + (
                    f", baseline={baseline['error_rms']:.3f}, "
                    "improvement="
                    f"{100.0 * (baseline['error_rms'] - data['error_rms']) / baseline['error_rms']:+.1f}%"
                    if baseline is not None and baseline["error_rms"] else ""
                )
            )
        status.set(
            f"{args.condition} | {args.parameters}\n" + "\n".join(summaries)
        )
        figure.tight_layout()
        canvas.draw()
        window.after(refresh_ms, update)

    update()
    window.mainloop()


if __name__ == "__main__":
    main()
