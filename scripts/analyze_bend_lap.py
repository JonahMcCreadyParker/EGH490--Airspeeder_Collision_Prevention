#!/usr/bin/env python3
"""Compare speed/tracking logs; PX4 estimates are not Gazebo ground truth."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def analyse(folder):
    with (folder/"flight.csv").open() as f:
        rows = [r for r in csv.DictReader(f) if r["phase"] == "LAP"]
    if len(rows) < 2 or "measured_horizontal_speed_mps" not in rows[0]:
        raise ValueError(f"{folder}: requires instrumented LAP samples")
    summary = json.loads((folder/"summary.json").read_text()) if (folder/"summary.json").exists() else {}
    fields = ["sim_time_s", "phase_distance_m", "measured_horizontal_speed_mps", "nominal_speed_mps",
              "reference_speed_mps", "tracking_factor", "reference_error_m", "cross_track_m"]
    data = {k: np.array([float(r[k]) for r in rows]) for k in fields}
    time = data["sim_time_s"]-data["sim_time_s"][0]
    grid = np.arange(time[0], time[-1], 0.1)
    measured = np.interp(grid, time, data["measured_horizontal_speed_mps"])
    # Fixed one-second smoothing for comparable noise-sensitive speed metrics.
    smoothed = np.convolve(np.pad(measured, (5, 5), mode="edge"), np.ones(11)/11, mode="valid")
    acceleration = np.gradient(smoothed, 0.1)
    dt = np.diff(time)
    interior = (data["phase_distance_m"] > 30) & (data["phase_distance_m"] < data["phase_distance_m"].max()-30)
    report = dict(run=str(folder), lap_completed=summary.get("lap_completed", False),
                  flight_completed=summary.get("completed", False), lap_duration_s=float(time[-1]),
                  average_measured_horizontal_speed_mps=float(np.trapz(data["measured_horizontal_speed_mps"],time)/time[-1]),
                  interior_speed_p10_mps=float(np.percentile(data["measured_horizontal_speed_mps"][interior],10)),
                  interior_min_measured_speed_mps=float(data["measured_horizontal_speed_mps"][interior].min()),
                  measured_speed_variation_1s_smoothed_mps=float(np.abs(np.diff(smoothed)).sum()),
                  measured_acceleration_rms_1s_smoothed_mps2=float(np.sqrt(np.mean(acceleration**2))),
                  tracking_slowdown_fraction=float(np.sum(dt*(data["tracking_factor"][:-1] < .99))/np.sum(dt)),
                  minimum_tracking_factor=float(data["tracking_factor"].min()),
                  max_reference_error_m=float(data["reference_error_m"].max()),
                  reference_error_rmse_m=float(np.sqrt(np.mean(data["reference_error_m"]**2))),
                  max_cross_track_m=float(data["cross_track_m"].max()),
                  source="PX4 estimated velocity and position; not ground truth")
    fig, axes = plt.subplots(4,1,figsize=(11,12))
    for k,label in [("nominal_speed_mps","Nominal plan"),("reference_speed_mps","Scaled feedforward"),
                    ("measured_horizontal_speed_mps","PX4 measured horizontal")]:
        axes[0].plot(time,data[k],label=label,linewidth=1)
        axes[1].plot(data["phase_distance_m"],data[k],label=label,linewidth=1)
    axes[0].set(xlabel="Simulation time since lap start (s)",ylabel="Speed (m/s)")
    axes[1].set(xlabel="Reference lap distance (m)",ylabel="Speed (m/s)")
    axes[0].legend()
    axes[2].plot(time,data["reference_error_m"],label="Reference error (m)")
    axes[2].plot(time,data["cross_track_m"],label="Cross-track (m)")
    axes[2].plot(time,data["tracking_factor"],label="Tracking factor")
    axes[2].set(xlabel="Simulation time (s)",ylabel="Error / factor")
    axes[2].legend()
    axes[3].plot(grid,acceleration)
    axes[3].set(xlabel="Simulation time (s)",ylabel="Measured acceleration (m/s²)",title="Speed derivative after 1 s smoothing")
    for ax in axes:
        ax.grid(alpha=.25)
    fig.tight_layout()
    fig.savefig(folder/"speed_diagnostics.png",dpi=150)
    plt.close(fig)
    (folder/"speed_metrics.json").write_text(json.dumps(report,indent=2)+"\n")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    args = parser.parse_args()
    print(json.dumps([analyse(p) for p in args.runs],indent=2))
