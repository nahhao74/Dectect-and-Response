from __future__ import annotations

import argparse
import json
from pathlib import Path

from aegis.live_response_plot import load_vehicle_series


def write_paired_plots(
    baseline_root: Path,
    pipeline_root: Path,
    report_path: Path,
    output_dir: Path,
    parameters: str = "",
) -> list[Path]:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    report = json.loads(report_path.read_text(encoding="utf-8"))
    moving = report["modes"]["MOVING"]
    active = {
        (item["scenario_id"], item["vehicle"]): item
        for item in moving.get("active_scenarios", [])
    }
    output_dir.mkdir(parents=True, exist_ok=True)
    outputs = []
    for item in moving["scenarios"]:
        scenario = str(item["scenario_id"])
        vehicle = str(item["vehicle"])
        baseline = load_vehicle_series(baseline_root, vehicle, scenario)
        pipeline = load_vehicle_series(pipeline_root, vehicle, scenario)
        if baseline is None or pipeline is None:
            raise ValueError(f"Missing paired rows for UAV {vehicle} {scenario}")

        figure, axes = plt.subplots(5, 1, figsize=(12, 14), sharex=True)
        axes[0].plot(
            baseline["time"], baseline["force_x"],
            color="tab:orange", label="Fx body (forward)",
        )
        axes[0].plot(
            baseline["time"], baseline["force_y"],
            color="tab:purple", label="Fy body (left)",
        )
        axes[0].set_ylabel("force (N)")

        axes[1].plot(baseline["time"], baseline["vx_ref"], "k--", label="vx ref")
        axes[1].plot(
            baseline["time"], baseline["vy_ref"],
            color="0.5", linestyle="--", label="vy ref",
        )
        axes[1].plot(baseline["time"], baseline["vx_meas"], "r:", label="vx baseline")
        axes[1].plot(baseline["time"], baseline["vy_meas"], "m:", label="vy baseline")
        axes[1].plot(pipeline["time"], pipeline["vx_meas"], color="tab:blue", label="vx pipeline")
        axes[1].plot(pipeline["time"], pipeline["vy_meas"], color="tab:green", label="vy pipeline")
        axes[1].set_ylabel("velocity (m/s)")

        axes[2].plot(
            baseline["time"], baseline["error_x"], "r:", label="ex baseline",
        )
        axes[2].plot(
            baseline["time"], baseline["error_y"], "m:", label="ey baseline",
        )
        axes[2].plot(
            pipeline["time"], pipeline["error_x"], color="tab:blue",
            label="ex pipeline",
        )
        axes[2].plot(
            pipeline["time"], pipeline["error_y"], color="tab:green",
            label="ey pipeline",
        )
        axes[2].set_ylabel("signed error (m/s)")

        axes[3].plot(
            baseline["time"], baseline["error"], "r:", label="error baseline",
        )
        axes[3].plot(
            pipeline["time"], pipeline["error"], color="tab:green",
            label="error pipeline",
        )
        axes[3].set_ylabel("|velocity error| (m/s)")

        axes[4].plot(
            baseline["time"], baseline["acceleration_setpoint_x"], "r:",
            label="ax sp baseline",
        )
        axes[4].plot(
            baseline["time"], baseline["acceleration_setpoint_y"], "m:",
            label="ay sp baseline",
        )
        axes[4].plot(
            pipeline["time"], pipeline["acceleration_setpoint_x"],
            color="tab:blue", label="ax sp pipeline",
        )
        axes[4].plot(
            pipeline["time"], pipeline["acceleration_setpoint_y"],
            color="tab:green", label="ay sp pipeline",
        )
        axes[4].set_ylabel("PX4 accel sp (m/s²)")
        axes[4].set_xlabel("scenario time (s)")
        for axis in axes:
            axis.grid(True, alpha=0.25)
            axis.legend(loc="upper right", fontsize=8)

        active_item = active.get((scenario, vehicle))
        active_text = (
            f" | active improvement={active_item['improvement_percent']:+.2f}%"
            if active_item else ""
        )
        figure.suptitle(
            f"{scenario} / UAV {vehicle} / {baseline['motion']} / "
            f"{baseline['wind_class']} / {baseline['force_n']:.2f} N "
            f"@ {baseline['wind_direction_deg']:.1f}° body-FLU\n"
            f"full improvement={item['improvement_percent']:+.2f}%"
            f"{active_text} | {parameters}"
        )
        figure.tight_layout()
        path = output_dir / f"{scenario}_uav_{vehicle.lower()}.png"
        figure.savefig(path, dpi=150)
        plt.close(figure)
        outputs.append(path)
    return outputs


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--baseline", type=Path, required=True)
    parser.add_argument("--pipeline", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--parameters", default="")
    args = parser.parse_args()
    outputs = write_paired_plots(
        args.baseline, args.pipeline, args.report, args.output_dir,
        args.parameters,
    )
    print(f"PAIRED_RESPONSE_PLOTS={args.output_dir} images={len(outputs)}")


if __name__ == "__main__":
    main()
